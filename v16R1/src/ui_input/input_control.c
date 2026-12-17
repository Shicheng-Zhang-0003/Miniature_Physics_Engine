/* GTK4: Full port — mirrors GTK3 logic with GtkEventControllerKey/Motion/Gesture signatures. */
#include "../mpe_engine.h"
#include "input_control.h"
#include "input_state.h"
#include "camera.h"
#include "mouse_lock.h"
#include "editor.h"
#include "cad_menus.h"
#include "cad_window.h" /* MIG WP8: CAD menus are scoped to the CAD window */
#include "../cad/cad_menu_logic.h" /* CAD_MENU_PAGE_* source of truth */
#include <gdk/gdkkeysyms.h>
extern camera main_camera_fov;
extern int selected_object;
void initialize_input (input_status *s) {
    if (!s)
        return;
    s -> w_key_pressed = false;
    s -> a_key_pressed = false;
    s -> s_key_pressed = false;
    s -> d_key_pressed = false;
    s -> space_key_pressed = false;
    s -> shift_key_pressed = false;
    s -> escape_key_pressed = false;
    s -> f_key_pressed = false;
    s -> g_key_pressed = false;
    s -> v_key_pressed = false;
    s -> b_key_pressed = false;
    s -> n_key_pressed = false;
    s -> c_key_pressed = false;
    s -> m_key_pressed = false;
    s -> comma_key_pressed = false;
    s -> period_key_pressed = false;
    s -> p_key_pressed = false;
    s -> o_key_pressed = false;
    s -> t_key_pressed = false;
    s -> situation_cursor = 0;
    s -> r_key_pressed = false;
    s -> i_key_pressed = false;
    s -> j_key_pressed = false;
    s -> k_key_pressed = false;
    s -> l_key_pressed = false;
    s -> is_menu_open = false;
    s -> menu_1_pressed = false;
    s -> menu_2_pressed = false;
    s -> menu_3_pressed = false;
    s -> menu_4_pressed = false;
    s -> menu_5_pressed = false;
    s -> menu_6_pressed = false;
    s -> menu_7_pressed = false;
    s -> ecosystem_keybinds_active = false;
    s -> ecosystem_digit_pressed = 0;
    s -> cad_menu_level = 0;
    s -> spawner_menu_level = 0;
    s -> velocity_menu_level = 0;
    s -> object_menu_level = 0;
    s -> current_spawn_type = 0;
    s -> up_arrow_pressed = false;
    s -> down_arrow_pressed = false;
    s -> enter_key_pressed = false;
    s -> e_key_pressed = false;
    s -> stability_test_pressed = false;
    s -> sleep_wake_test_pressed = false;
    s -> editor_torture_pressed = false;
    s -> spawn_stress_pressed = false;
    s -> validation_report_pressed = false;
    s -> debug_terminal_pressed = false;
    s -> long_run_validation_pressed = false;
    s -> config_torture_pressed = false;
    s -> is_mouse_locked = false;
    s -> is_debug_mode_active = false;
    s -> right_mouse_button_clicked = false;
    s -> middle_mouse_button_clicked = false;
    s -> lmb_pressed = false;
    s -> lmb_released = false;
    s -> mouse_delta_x = 0;
    s -> mouse_delta_y = 0;
    s -> suppress_mouse_delta = false;
    s -> marked_joint_object_index = -1;
    s -> enter_spawn_held = false;
}
void input_control_attach_controllers (GtkWidget *w, gpointer ud) {
    (void) w;
    (void) ud;
}
gboolean on_keypress (GtkEventControllerKey *w, guint keyval, guint keycode, GdkModifierType state,
                      gpointer user_data_stored) {
    (void) w;
    (void) keycode;
    (void) state;
    input_status *st = (input_status *) user_data_stored;
    /* An open CAD menu owns the keyboard BEFORE any latch below can be
     * set: G/H/J/K are menu moves (not robot drive), 7/8/9 are page
     * switches (not spawner/velocity menus), and 0 closes the menu. */
    if (st -> cad_menu_level > 0 && cad_menus_key_press (keyval)) {
        return TRUE;
    }
    /* While the CAD window is open its 7/8/9 pages own those digits —
     * the spawner/velocity/scene menus must not also fire. */
    const int cad_ctx = cad_window_active ();
    /* Ecosystem keybind mode (Scene Menu 9 -> option 7): the loaded module
     * ecosystem owns the keyboard. Engine-only keys stop arming latches so
     * they cannot fight the ecosystem — its hotbar digits 1-8 sat behind
     * the engine's 0-9 menu keys (0 debug, 1 terminal, 2 CAD, 5 module
     * menu, 6 config, 7 velocity, 8 spawner). Digits 1-8 are delivered on
     * ecosystem_digit_pressed (consumed by the ecosystem view tick); 9
     * stays reserved in BOTH modes because it opens the scene menu, which
     * is how this mode is switched back off. With the scene menu open,
     * digits 1-7 drive the menu and 8 is swallowed. Modal states that
     * already own the keyboard (CAD window/menus, config menus) are
     * exempt and keep their behaviour in either mode. Movement keys
     * (WASD/Space/Shift/Esc) still latch — both binding sets share them.
     * Releases are never gated (on_key_released), so no latch can stick. */
    if (st -> ecosystem_keybinds_active && !cad_ctx && st -> cad_menu_level == 0 &&
        !config_menu_is_open () && !module_config_menu_is_open ()) {
        const bool menu_open = st -> is_menu_open;
        const bool is_digit = (keyval >= GDK_KEY_1 && keyval <= GDK_KEY_8);
        const bool is_kp_digit = (keyval >= GDK_KEY_KP_1 && keyval <= GDK_KEY_KP_8);
        if (!menu_open && (is_digit || is_kp_digit)) {
            st -> ecosystem_digit_pressed =
                is_digit ? (int) (keyval - GDK_KEY_1) + 1 : (int) (keyval - GDK_KEY_KP_1) + 1;
            return FALSE;
        }
        const bool engine_only =
            keyval == GDK_KEY_0 || keyval == GDK_KEY_KP_0 || keyval == GDK_KEY_KP_9 ||
            keyval == GDK_KEY_F5 || keyval == GDK_KEY_F6 || keyval == GDK_KEY_F7 ||
            keyval == GDK_KEY_F8 || keyval == GDK_KEY_F9 || keyval == GDK_KEY_F10 ||
            keyval == GDK_KEY_F11 ||
            keyval == GDK_KEY_e || keyval == GDK_KEY_E || keyval == GDK_KEY_f || keyval == GDK_KEY_F ||
            keyval == GDK_KEY_r || keyval == GDK_KEY_R ||
            keyval == GDK_KEY_g || keyval == GDK_KEY_G || keyval == GDK_KEY_v || keyval == GDK_KEY_V ||
            keyval == GDK_KEY_b || keyval == GDK_KEY_B || keyval == GDK_KEY_n || keyval == GDK_KEY_N ||
            keyval == GDK_KEY_c || keyval == GDK_KEY_C || keyval == GDK_KEY_m || keyval == GDK_KEY_M ||
            keyval == GDK_KEY_p || keyval == GDK_KEY_P || keyval == GDK_KEY_o || keyval == GDK_KEY_O ||
            keyval == GDK_KEY_t || keyval == GDK_KEY_T ||
            keyval == GDK_KEY_i || keyval == GDK_KEY_I || keyval == GDK_KEY_j || keyval == GDK_KEY_J ||
            keyval == GDK_KEY_k || keyval == GDK_KEY_K || keyval == GDK_KEY_l || keyval == GDK_KEY_L ||
            keyval == GDK_KEY_comma || keyval == GDK_KEY_less ||
            keyval == GDK_KEY_period || keyval == GDK_KEY_greater ||
            keyval == GDK_KEY_Up || keyval == GDK_KEY_Down ||
            keyval == GDK_KEY_Return || keyval == GDK_KEY_KP_Enter;
        if (engine_only) { return FALSE; }
        if (menu_open && keyval == GDK_KEY_8) { return FALSE; }
        /* Scene-menu digits 1-7 (menu open) and 9 (either state) fall
         * through to their existing blocks below. */
    }
    if (keyval == GDK_KEY_w || keyval == GDK_KEY_W)
        st -> w_key_pressed = true;
    if (keyval == GDK_KEY_a || keyval == GDK_KEY_A)
        st -> a_key_pressed = true;
    if (keyval == GDK_KEY_s || keyval == GDK_KEY_S)
        st -> s_key_pressed = true;
    if (keyval == GDK_KEY_d || keyval == GDK_KEY_D)
        st -> d_key_pressed = true;
    if (keyval == GDK_KEY_e || keyval == GDK_KEY_E)
        st -> e_key_pressed = true;
    if (keyval == GDK_KEY_f || keyval == GDK_KEY_F)
        st -> f_key_pressed = true;
    if (keyval == GDK_KEY_r || keyval == GDK_KEY_R)
        st -> r_key_pressed = true;
    /* Robot keyboard drive (G V B N C M). Free globally — microvim's
     * same-letter vim-keys are modal (editor only), so no conflict. */
    if (keyval == GDK_KEY_g || keyval == GDK_KEY_G)
        st -> g_key_pressed = true;
    if (keyval == GDK_KEY_v || keyval == GDK_KEY_V)
        st -> v_key_pressed = true;
    if (keyval == GDK_KEY_b || keyval == GDK_KEY_B)
        st -> b_key_pressed = true;
    if (keyval == GDK_KEY_n || keyval == GDK_KEY_N)
        st -> n_key_pressed = true;
    if (keyval == GDK_KEY_c || keyval == GDK_KEY_C)
        st -> c_key_pressed = true;
    if (keyval == GDK_KEY_m || keyval == GDK_KEY_M)
        st -> m_key_pressed = true;
    /* Robot keyboard intake/shoot. Shifted or not (`,`/`<`, `.`/`>`): the
     * physical key is what matters, not the modifier. */
    if (keyval == GDK_KEY_comma || keyval == GDK_KEY_less)
        st -> comma_key_pressed = true;
    if (keyval == GDK_KEY_period || keyval == GDK_KEY_greater)
        st -> period_key_pressed = true;
    /* SANDBOX S1: freeze (P) and frame-step (O). */
    if (keyval == GDK_KEY_p || keyval == GDK_KEY_P)
        st -> p_key_pressed = true;
    if (keyval == GDK_KEY_o || keyval == GDK_KEY_O)
        st -> o_key_pressed = true;
    /* SANDBOX S4a: toggle the resize panel. */
    if (keyval == GDK_KEY_t || keyval == GDK_KEY_T)
        st -> t_key_pressed = true;
    if (keyval == GDK_KEY_F5)
        st -> stability_test_pressed = true;
    if (keyval == GDK_KEY_F6)
        st -> sleep_wake_test_pressed = true;
    if (keyval == GDK_KEY_F7)
        st -> editor_torture_pressed = true;
    if (keyval == GDK_KEY_F8)
        st -> spawn_stress_pressed = true;
    if (keyval == GDK_KEY_F9)
        st -> validation_report_pressed = true;
    if (keyval == GDK_KEY_F10)
        st -> long_run_validation_pressed = true;
    if (keyval == GDK_KEY_F11)
        st -> config_torture_pressed = true;
    if (keyval == GDK_KEY_i || keyval == GDK_KEY_I)
        st -> i_key_pressed = true;
    if (keyval == GDK_KEY_j || keyval == GDK_KEY_J)
        st -> j_key_pressed = true;
    if (keyval == GDK_KEY_k || keyval == GDK_KEY_K)
        st -> k_key_pressed = true;
    if (keyval == GDK_KEY_l || keyval == GDK_KEY_L)
        st -> l_key_pressed = true;
    if ((keyval == GDK_KEY_9) && !config_menu_is_open () && !cad_ctx && st -> cad_menu_level == 0) {
        st -> spawner_menu_level = 0;
        st -> velocity_menu_level = 0;
        st -> object_menu_level = 0;
        st -> is_menu_open = !st -> is_menu_open;
    }
    if ((keyval == GDK_KEY_8) && !config_menu_is_open () && !cad_ctx && st -> cad_menu_level == 0) {
        st -> is_menu_open = false;
        st -> velocity_menu_level = 0;
        st -> object_menu_level = 0;
        if (st -> spawner_menu_level > 0)
            st -> spawner_menu_level = 0;
        else
        st -> spawner_menu_level = 1;
    }
    if ((keyval == GDK_KEY_7) && !config_menu_is_open () && !cad_ctx && st -> cad_menu_level == 0 &&
        !st -> is_menu_open) {
        st -> is_menu_open = false;
        st -> spawner_menu_level = 0;
        st -> object_menu_level = 0;
        if (st -> velocity_menu_level > 0)
            st -> velocity_menu_level = 0;
        else
        st -> velocity_menu_level = 1;
    }
    if ((keyval == GDK_KEY_6) && !st -> is_menu_open && st -> object_menu_level == 0) {
        st -> spawner_menu_level = 0;
        st -> velocity_menu_level = 0;
        st -> object_menu_level = 0;
        if (config_menu_is_open ())
            config_menu_close ();
        else
        config_menu_level_force_open ();
    }
    if (keyval == GDK_KEY_5) {
        /* Module menu (DESPOT-2026-10-23): with a kernel module loaded, 5
         * opens that module's own config menu — the 6 menu, but per module
         * system (parameters come from the bundle's mpe_module_config
         * contract). Scene menu 5 (config reset) is untouched: it only
         * surfaces through is_menu_open below. */
        if (module_config_menu_is_open ()) {
            module_config_menu_close ();
        } else if (!st -> is_menu_open && !config_menu_is_open () && st -> object_menu_level == 0 &&
                   module_config_menu_available ()) {
            module_config_menu_open ();
        }
    }
    if ((keyval == GDK_KEY_1) && !config_menu_is_open () && st -> is_debug_mode_active && !st -> is_menu_open &&
        st -> spawner_menu_level == 0 && st -> velocity_menu_level == 0 && st -> object_menu_level == 0)
        st -> debug_terminal_pressed = true;
    /* MIG WP4 4.6d: 2 toggles the CAD window — free state only (no
     * scene/config/module menu, no spawner/velocity/object menu), so
     * every menu keeps its own 2. Mutually exclusive with the menu
     * blocks below by these same guards. */
    if ((keyval == GDK_KEY_2) && !config_menu_is_open () && !module_config_menu_is_open () &&
        !st -> is_menu_open && st -> spawner_menu_level == 0 &&
        st -> velocity_menu_level == 0 && st -> object_menu_level == 0)
        st -> cad_window_pressed = true;
    /* Open a CAD page only from the ROOT state and only while the CAD
     * window is live. `cad_menus_set_level` is the authority: st's level
     * follows it, never leads it. */
    if (st -> cad_menu_level == 0 && cad_ctx && !editor_dialog_is_active () &&
        !st -> is_menu_open && !config_menu_is_open () &&
        !module_config_menu_is_open () && st -> spawner_menu_level == 0 &&
        st -> velocity_menu_level == 0 && st -> object_menu_level == 0) {
        int page = 0;
        if (keyval == GDK_KEY_7) { page = CAD_MENU_PAGE_SELECTION; }
        else if (keyval == GDK_KEY_8) { page = CAD_MENU_PAGE_ADD; }
        else if (keyval == GDK_KEY_9) { page = CAD_MENU_PAGE_GROUP; }
        if (page && cad_menus_set_level (page)) {
            st -> cad_menu_level = page;
            /* The opening digit is consumed here; it must never also be
             * interpreted as a page-8/9 action on the new page. */
            return TRUE;
        }
    }
    if (st -> is_menu_open) {
        if (keyval == GDK_KEY_1)
            st -> menu_1_pressed = true;
        if (keyval == GDK_KEY_2)
            st -> menu_2_pressed = true;
        if (keyval == GDK_KEY_3)
            st -> menu_3_pressed = true;
        if (keyval == GDK_KEY_4)
            st -> menu_4_pressed = true;
        if (keyval == GDK_KEY_5)
            st -> menu_5_pressed = true;
        if (keyval == GDK_KEY_6)
            st -> menu_6_pressed = true;
        if (keyval == GDK_KEY_7)
            st -> menu_7_pressed = true;
    }
    if (config_menu_is_open () && !module_config_menu_is_open ()) {
        if (keyval == GDK_KEY_0)
            config_menu_key_press (0);
        if (keyval == GDK_KEY_1)
            config_menu_key_press (1);
        if (keyval == GDK_KEY_2)
            config_menu_key_press (2);
        if (keyval == GDK_KEY_3)
            config_menu_key_press (3);
        if (keyval == GDK_KEY_4)
            config_menu_key_press (4);
        if (keyval == GDK_KEY_5)
            config_menu_key_press (5);
        if (keyval == GDK_KEY_7)
            config_menu_key_press (7);
        if (keyval == GDK_KEY_8)
            config_menu_key_press (8);
        if (keyval == GDK_KEY_9)
            config_menu_key_press (9);
    }
    if (module_config_menu_is_open ()) {
        /* Module menu open: 0-9 drive it (5 handled by the toggle above,
         * which closes; no fall-through into scene/config spawner keys). */
        if (keyval == GDK_KEY_0)
            module_config_menu_key_press (0);
        if (keyval == GDK_KEY_1)
            module_config_menu_key_press (1);
        if (keyval == GDK_KEY_2)
            module_config_menu_key_press (2);
        if (keyval == GDK_KEY_3)
            module_config_menu_key_press (3);
        if (keyval == GDK_KEY_4)
            module_config_menu_key_press (4);
        if (keyval == GDK_KEY_6)
            module_config_menu_key_press (6);
        if (keyval == GDK_KEY_7)
            module_config_menu_key_press (7);
        if (keyval == GDK_KEY_8)
            module_config_menu_key_press (8);
        if (keyval == GDK_KEY_9)
            module_config_menu_key_press (9);
    }
    if ((st -> spawner_menu_level > 0) || (st -> velocity_menu_level > 0) || (st -> object_menu_level > 0)) {
        if (keyval == GDK_KEY_Up)
            st -> up_arrow_pressed = true;
        if (keyval == GDK_KEY_Down)
            st -> down_arrow_pressed = true;
        if (keyval == GDK_KEY_Return || keyval == GDK_KEY_KP_Enter)
            st -> enter_key_pressed = true;
    }
    if (st -> spawner_menu_level == 1) {
        if (keyval == GDK_KEY_1)
            st -> spawner_menu_level = 2;
        if (keyval == GDK_KEY_2)
            st -> spawner_menu_level = 5;
        if (keyval == GDK_KEY_3)
            st -> spawner_menu_level = 8;
        if (keyval == GDK_KEY_4)
            st -> spawner_menu_level = 9;
        /* MIG WP2.6 spawn-menu: shared hull dial screen. */
        if (keyval == GDK_KEY_5)
            st -> spawner_menu_level = 13;
    } else if (st -> spawner_menu_level == 2) {
        if (keyval == GDK_KEY_1)
            st -> spawner_menu_level = 3;
        if (keyval == GDK_KEY_2)
            st -> spawner_menu_level = 4;
    } else if (st -> spawner_menu_level == 5) {
        if (keyval == GDK_KEY_1)
            st -> spawner_menu_level = 6;
        if (keyval == GDK_KEY_2)
            st -> spawner_menu_level = 7;
    } else if (st -> spawner_menu_level == 13) {
        if (keyval == GDK_KEY_1)
            st -> spawner_menu_level = 14;
        if (keyval == GDK_KEY_2)
            st -> spawner_menu_level = 15;
        if (keyval == GDK_KEY_3)
            st -> spawner_menu_level = 16;
        /* MIG WP2.6 2.6.6b: composite.hull is UNREACHABLE from the GUI
         * config menu (both pages' digit keys are routed; 6 is the
         * close toggle), so the hull dial screen carries the toggle
         * itself — the config_menu save/reset direct-action precedent.
         * The world reads &g_cfg live (no foreign config), so the flip
         * takes effect on the next pair check. Stays on this level so
         * the overlay shows the new state. */
        if (keyval == GDK_KEY_4) {
            g_cfg.composite.hull = g_cfg.composite.hull ? 0 : 1;
            fprintf (stderr, "[spawner] composite.hull = %d (%s)\n", g_cfg.composite.hull,
                     g_cfg.composite.hull ? "hull contacts ON" : "hull contacts OFF");
        }
        /* MIG WP4 4.6s: the ell's own polar diameter dial. */
        if (keyval == GDK_KEY_5)
            st -> spawner_menu_level = 17;
    } else if (st -> spawner_menu_level == 9) {
        if (keyval == GDK_KEY_1)
            st -> spawner_menu_level = 10;
        if (keyval == GDK_KEY_2)
            st -> spawner_menu_level = 11;
        if (keyval == GDK_KEY_3)
            st -> spawner_menu_level = 12;
    }
    if (st -> velocity_menu_level == 1) {
        if (keyval == GDK_KEY_1)
            st -> velocity_menu_level = 2;
        if (keyval == GDK_KEY_2)
            st -> velocity_menu_level = 10;
        if (keyval == GDK_KEY_3)
            st -> velocity_menu_level = 20;
    } else if (st -> velocity_menu_level == 2) {
        if (keyval == GDK_KEY_1)
            st -> velocity_menu_level = 3;
        if (keyval == GDK_KEY_2)
            st -> velocity_menu_level = 4;
    } else if (st -> velocity_menu_level == 20) {
        if (keyval == GDK_KEY_1)
            st -> velocity_menu_level = 21;
        if (keyval == GDK_KEY_2)
            st -> velocity_menu_level = 22;
        if (keyval == GDK_KEY_3)
            st -> velocity_menu_level = 23;
        if (keyval == GDK_KEY_4)
            st -> velocity_menu_level = 24;
        if (keyval == GDK_KEY_5)
            st -> velocity_menu_level = 25;
    } else if (st -> velocity_menu_level == 10) {
        if (keyval == GDK_KEY_1)
            st -> velocity_menu_level = 11;
        if (keyval == GDK_KEY_2)
            st -> velocity_menu_level = 12;
    }
    if (st -> object_menu_level == 1) {
        if (keyval == GDK_KEY_1)
            st -> object_menu_level = 2;
        if (keyval == GDK_KEY_2)
            st -> object_menu_level = 3;
        if (keyval == GDK_KEY_3)
            st -> object_menu_level = 4;
        if (keyval == GDK_KEY_4) {
            st -> object_menu_level = 5;
            st -> situation_cursor = 0; /* SANDBOX S2: open on the first row */
        }
        if (keyval == GDK_KEY_5)
            st -> object_menu_level = 6;
        if (keyval == GDK_KEY_6) {
            if (st -> marked_joint_object_index != -1 && st -> marked_joint_object_index != selected_object)
                st -> object_menu_level = 7;
            else
            st -> object_menu_level = 8;
        }
        if (keyval == GDK_KEY_7 && !config_menu_is_open ()) {
            if (st -> marked_joint_object_index != -1 && st -> marked_joint_object_index != selected_object)
                st -> object_menu_level = 8;
        }
    } else if (st -> object_menu_level == 8) {
        if (keyval == GDK_KEY_1)
            st -> object_menu_level = 81;
        if (keyval == GDK_KEY_2)
            st -> object_menu_level = 82;
        if (keyval == GDK_KEY_3)
            st -> object_menu_level = 83;
        if (keyval == GDK_KEY_4)
            st -> object_menu_level = 84;
        if (keyval == GDK_KEY_5)
            st -> object_menu_level = 85;
        if (keyval == GDK_KEY_6)
            st -> object_menu_level = 86;
        if (keyval == GDK_KEY_7 && !config_menu_is_open ())
            st -> object_menu_level = 87;
        if (keyval == GDK_KEY_8 && !config_menu_is_open ())
            st -> object_menu_level = 88;
    }
    if (((keyval == GDK_KEY_Return || keyval == GDK_KEY_KP_Enter) && !st -> is_menu_open && st -> spawner_menu_level == 0 &&
         st -> velocity_menu_level == 0 && st -> object_menu_level == 0))
        st -> enter_spawn_held = true;
    if (keyval == GDK_KEY_space || keyval == GDK_KEY_KP_Space)
        st -> space_key_pressed = true;
    if (keyval == GDK_KEY_Shift_L || keyval == GDK_KEY_Shift_R)
        st -> shift_key_pressed = true;
    if (keyval == GDK_KEY_Escape)
        st -> escape_key_pressed = true;
    if ((keyval == GDK_KEY_0 || keyval == GDK_KEY_KP_0) && !config_menu_is_open ())
        st -> is_debug_mode_active = !st -> is_debug_mode_active;
    return FALSE;
}
gboolean on_key_released (GtkEventControllerKey *w, guint keyval, guint keycode, GdkModifierType state,
                          gpointer user_data_stored) {
    (void) w;
    (void) keycode;
    (void) state;
    input_status *st = (input_status *) user_data_stored;
    if (keyval == GDK_KEY_w || keyval == GDK_KEY_W)
        st -> w_key_pressed = false;
    if (keyval == GDK_KEY_a || keyval == GDK_KEY_A)
        st -> a_key_pressed = false;
    if (keyval == GDK_KEY_s || keyval == GDK_KEY_S)
        st -> s_key_pressed = false;
    if (keyval == GDK_KEY_d || keyval == GDK_KEY_D)
        st -> d_key_pressed = false;
    if (keyval == GDK_KEY_r || keyval == GDK_KEY_R)
        st -> r_key_pressed = false;
    if (keyval == GDK_KEY_g || keyval == GDK_KEY_G)
        st -> g_key_pressed = false;
    if (keyval == GDK_KEY_v || keyval == GDK_KEY_V)
        st -> v_key_pressed = false;
    if (keyval == GDK_KEY_b || keyval == GDK_KEY_B)
        st -> b_key_pressed = false;
    if (keyval == GDK_KEY_n || keyval == GDK_KEY_N)
        st -> n_key_pressed = false;
    if (keyval == GDK_KEY_c || keyval == GDK_KEY_C)
        st -> c_key_pressed = false;
    if (keyval == GDK_KEY_m || keyval == GDK_KEY_M)
        st -> m_key_pressed = false;
    if (keyval == GDK_KEY_comma || keyval == GDK_KEY_less)
        st -> comma_key_pressed = false;
    if (keyval == GDK_KEY_period || keyval == GDK_KEY_greater)
        st -> period_key_pressed = false;
    /* SANDBOX S1: freeze (P) and frame-step (O) release latches. */
    if (keyval == GDK_KEY_p || keyval == GDK_KEY_P)
        st -> p_key_pressed = false;
    if (keyval == GDK_KEY_o || keyval == GDK_KEY_O)
        st -> o_key_pressed = false;
    /* SANDBOX S4a: resize panel toggle release latch. */
    if (keyval == GDK_KEY_t || keyval == GDK_KEY_T)
        st -> t_key_pressed = false;
    if (keyval == GDK_KEY_i || keyval == GDK_KEY_I)
        st -> i_key_pressed = false;
    if (keyval == GDK_KEY_j || keyval == GDK_KEY_J)
        st -> j_key_pressed = false;
    if (keyval == GDK_KEY_k || keyval == GDK_KEY_K)
        st -> k_key_pressed = false;
    if (keyval == GDK_KEY_l || keyval == GDK_KEY_L)
        st -> l_key_pressed = false;
    if (keyval == GDK_KEY_space || keyval == GDK_KEY_KP_Space)
        st -> space_key_pressed = false;
    if (keyval == GDK_KEY_Shift_L || keyval == GDK_KEY_Shift_R)
        st -> shift_key_pressed = false;
    if (keyval == GDK_KEY_Return || keyval == GDK_KEY_KP_Enter)
        st -> enter_spawn_held = false;
    return FALSE;
}
gboolean on_mouse_movements (GtkEventControllerMotion *ctrl, double x, double y, gpointer ud) {
    (void) ctrl;
    input_status *st = (input_status *) ud;
    if (!st)
        st = &main_inputs;
    static double last_x = -1, last_y = -1;
    if (!st -> is_mouse_locked) {
        last_x = -1;
        last_y = -1;
        return FALSE;
    }
    if (st -> suppress_mouse_delta) {
        last_x = -1;
        last_y = -1;
        return FALSE;
    }
    /* With the Wayland relative pointer live, absolute cursor coordinates are
     * meaningless: the cursor is unconstrained (and under a lock, frozen).
     * Ignore x/y and let the per-frame poll feed mouse_delta_x/y from the
     * accumulated relative deltas. See input_control_poll_locked_mouse(). */
    if (mouse_lock_relative_active ()) {
        /* Do NOT drain here. A locked pointer suppresses wl_pointer.motion
         * entirely, so this GTK handler never runs while the lock is active.
         * The deltas are consumed by input_control_poll_locked_mouse() once
         * per frame; draining here as well would double-count on
         * compositors that still deliver motion while locked. */
        last_x = -1;
        last_y = -1;
        return FALSE;
    } GtkWidget *w = gtk_event_controller_get_widget (GTK_EVENT_CONTROLLER (ctrl));
    int ww = w ? gtk_widget_get_width (w) : 800;
    int wh = w ? gtk_widget_get_height (w) : 600;
    if (ww <= 0 || wh <= 0) {
        ww = 800;
        wh = 600;
    }
    /* First motion event after lock: initialise reference without
     * emitting a huge jump delta (old code used last=-1, so dx=x+1
     * yanked the camera half-screen on first move / click). */
    if (last_x < -0.5 || last_y < -0.5) {
        last_x = x;
        last_y = y;
        return FALSE;
    } double dx = x - last_x;
    double dy = y - last_y;
    if (dx > ww / 2)
        dx = ww / 2;
    if (dx < -ww / 2)
        dx = -ww / 2;
    if (dy > wh / 2)
        dy = wh / 2;
    if (dy < -wh / 2)
        dy = -wh / 2;
    if (dx != 0 || dy != 0) {
        /* Accumulate, for the same reason as the relative path above: the
         * camera consumes the delta once per frame, and GTK may deliver
         * several motion events before then. */
        st -> mouse_delta_x += (float) dx;
        st -> mouse_delta_y += -(float) dy;
    }
    /* Track actual cursor position. On X11 reset_centre() warps back
     * to the surface centre (no-op on Wayland, where warping is
     * forbidden) — in that case keep last at the warped centre so
     * the next delta stays relative. We detect X11 by display type
     * indirectly: reset_centre is a no-op off-X11, so unconditionally
     * updating to x/y is correct on Wayland and harmless on X11
     * (next event after warp will re-anchor). */
    last_x = x;
    last_y = y;
    mouse_lock_reset_centre (w);
    return FALSE;
}
/* Drain Wayland relative-pointer deltas once per frame, before the camera
 * consumes them. The locked pointer intentionally stops wl_pointer.motion
 * events, so on_mouse_movements() is never called while the lock works --
 * draining there made the mouse appear completely dead on Wayland. This is
 * the only consumer of the accumulated deltas. */
void input_control_poll_locked_mouse (void) {
    if (!main_inputs.is_mouse_locked)
        return;
    if (!mouse_lock_relative_active ())
        return;
    double rdx = 0.0, rdy = 0.0;
    if (!mouse_lock_take_relative_delta (&rdx, &rdy))
        return;
    float cx = 0.0f, cy = 0.0f;
    (void) mouse_lock_relative_to_camera (rdx, rdy, &cx, &cy);
    main_inputs.mouse_delta_x += cx;
    main_inputs.mouse_delta_y += cy;
}
gboolean on_button_press (GtkGestureClick *gest, int n_press, double x, double y, gpointer user_data_stored) {
    (void) x;
    (void) y;
    (void) n_press;
    input_status *st = (input_status *) user_data_stored;
    if (!st)
        st = &main_inputs;
    if (!gest || !GTK_IS_GESTURE_SINGLE (gest))
        return FALSE;
    guint btn = gtk_gesture_single_get_current_button (GTK_GESTURE_SINGLE (gest));
    if (btn == 2)
        st -> middle_mouse_button_clicked = true;
    if (btn == 3)
        st -> right_mouse_button_clicked = true;
    /* SANDBOX S4b: LMB grabs only in FPS mode — the click that ACQUIRES
     * the lock must not also grab whatever is under the crosshair. */
    if (btn == 1 && st -> is_mouse_locked)
        st -> lmb_pressed = true;
    if (!st -> is_mouse_locked) {
        GtkWidget *target = NULL;
        if (g_gl_area && GTK_IS_WIDGET (g_gl_area))
            target = g_gl_area;
        else if (GTK_IS_EVENT_CONTROLLER (gest))
            target = gtk_event_controller_get_widget (GTK_EVENT_CONTROLLER (gest));
        if (!target || !GTK_IS_WIDGET (target)) {
            st -> is_mouse_locked = true;
            st -> mouse_delta_x = 0;
            st -> mouse_delta_y = 0;
            return FALSE;
        } st -> mouse_delta_x = 0;
        st -> mouse_delta_y = 0;
        st -> is_mouse_locked = true;
        /* Both now Wayland-safe no-ops off-X11; must never segfault. */
        mouse_lock_enable (target);
        mouse_lock_reset_centre (target);
    } return FALSE;
}
gboolean on_button_release (GtkGestureClick *gest, int n_press, double x, double y, gpointer user_data_stored) {
    input_status *st = (input_status *) user_data_stored;
    if (!st)
        st = &main_inputs;
    (void) n_press;
    (void) x;
    (void) y;
    if (!gest || !GTK_IS_GESTURE_SINGLE (gest)) {
        st -> middle_mouse_button_clicked = false;
        st -> right_mouse_button_clicked = false;
        st -> lmb_released = true; /* end any active drag (S4b) */
        return FALSE;
    } guint btn = gtk_gesture_single_get_current_button (GTK_GESTURE_SINGLE (gest));
    /* During "released" current_button is often 0 (no button held).
     * Clear the matching flag, or both on 0 so single-clicks can't
     * leave a stuck right/middle flag that raycasts/deletes forever. */
    if (btn == 2 || btn == 0)
        st -> middle_mouse_button_clicked = false;
    if (btn == 3 || btn == 0)
        st -> right_mouse_button_clicked = false;
    /* SANDBOX S4b: release ends the drag. Button 1 or the generic 0 —
     * the drag module no-ops a stray release when nothing is held. */
    if (btn == 1 || btn == 0)
        st -> lmb_released = true;
    return FALSE;
}
gboolean on_focus_out (GtkEventControllerFocus *ctrl, gpointer user_data_stored) {
    (void) ctrl;
    input_status *st = (input_status *) user_data_stored;
    if (!st)
        st = &main_inputs;
    st -> w_key_pressed = false;
    st -> a_key_pressed = false;
    st -> s_key_pressed = false;
    st -> d_key_pressed = false;
    st -> space_key_pressed = false;
    st -> shift_key_pressed = false;
    st -> escape_key_pressed = false;
    st -> f_key_pressed = false;
    st -> g_key_pressed = false;
    st -> v_key_pressed = false;
    st -> b_key_pressed = false;
    st -> n_key_pressed = false;
    st -> c_key_pressed = false;
    st -> m_key_pressed = false;
    st -> comma_key_pressed = false;
    st -> period_key_pressed = false;
    st -> p_key_pressed = false;
    st -> o_key_pressed = false;
    st -> t_key_pressed = false;
    st -> i_key_pressed = false;
    st -> j_key_pressed = false;
    st -> k_key_pressed = false;
    st -> l_key_pressed = false;
    st -> r_key_pressed = false;
    st -> up_arrow_pressed = false;
    st -> down_arrow_pressed = false;
    st -> enter_key_pressed = false;
    st -> e_key_pressed = false;
    st -> stability_test_pressed = false;
    st -> sleep_wake_test_pressed = false;
    st -> editor_torture_pressed = false;
    st -> spawn_stress_pressed = false;
    st -> validation_report_pressed = false;
    st -> long_run_validation_pressed = false;
    st -> config_torture_pressed = false;
    st -> debug_terminal_pressed = false;
    st -> enter_spawn_held = false;
    st -> mouse_delta_x = 0;
    st -> mouse_delta_y = 0;
    st -> right_mouse_button_clicked = false;
    st -> middle_mouse_button_clicked = false;
    st -> lmb_pressed = false;
    st -> lmb_released = true; /* SANDBOX S4b: focus loss mid-drag = drop */
    st -> suppress_mouse_delta = false;
    /* MIG WP4 4.6f: focus loss to ANOTHER TOPLEVEL (the CAD window, the
     * 4.4 panel, the resize panel) also releases the POINTER. The
     * relative-pointer lock is a GLOBAL grab: while it is live, mouse
     * motion over any window — the CAD window included — kept feeding
     * the main camera, and on X11 the re-centre warp fought the
     * cursor (the user's 2-window report: "the main engine was still
     * reacting to any input"). The gl_area-leave case (focus moved to
     * a child INSIDE the main window — terminal, menus) keeps the
     * pre-4.6f behavior: latches cleared above, lock retained. The
     * lock re-engages on the next deliberate main-window click. */
    GtkWidget *focus_widget = gtk_event_controller_get_widget (
        GTK_EVENT_CONTROLLER (ctrl));
    if (st -> is_mouse_locked && focus_widget != g_gl_area) {
        st -> is_mouse_locked = false;
        mouse_lock_disable (g_gl_area);
    }
    return FALSE;
}
