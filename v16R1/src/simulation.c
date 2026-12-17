#include "mpe_engine.h"
#include "core/mpe_platform.h"
#include "core/validation_report.h"
#include "physics/depenetration.h"
#include "core/simulation_camera.h"
#include "core/simulation_physics_loop.h"
#include "core/long_run_validation.h"
#include "ui_input/simulation_dispatch.h"
#include "ui_input/input_control.h"
#include "ui_input/gamepad_drive.h"
#include "ui_input/ftc_view.h"
#include "ui_input/ftc_traj.h"
#include "render/trail.h" /* SANDBOX S3: selected-object trail sampling */
#include "ecosystem/mpe_ecosystem.h"
#include <gtk/gtk.h>
#include <stdbool.h>
#include <stdlib.h>
#include <sys/stat.h>
#ifndef MPE_OS_WINDOWS
#include <unistd.h>
#endif /* MPE_TASK_39 access() */
// World Status right now
frame_timer main_timer;
/* RETIRED: obj_per_scene/object_count/object_capacity lived here.
 * Body storage is owned by the primary physics_world now; see
 * core/physics_world.h. This TU keeps app/diag state (timer, debug
 * counters) plus the GTK frame dispatch below. */
int debug_last_object_count = 0;
int debug_last_broadphase_pair_count = 0;
int debug_last_manifold_count = 0;
float debug_last_frame_time = 0.0f;
/* MPE_TASK_12_SLEEPING_COUNT_GLOBAL_BEGIN */
int debug_last_sleeping_object_count = 0;
/* MPE_TASK_12_SLEEPING_COUNT_GLOBAL_END */
/* MPE_TASK_09_MANIFOLD_OVERFLOW_COUNTER_BEGIN */
int debug_last_manifold_overflow_count = 0;
/* MPE_TASK_09_MANIFOLD_OVERFLOW_COUNTER_END */
/* MPE_TASK_20A_DEPENETRATION_HELPERS_BEGIN */
/* MPE_TASK_20A_DEPENETRATION_HELPERS_END */
gboolean physics_step_increment (gpointer user_data_pointer) {
    GtkWidget *parent_window = NULL;
    if (user_data_pointer) {
#ifdef MPE_GTK4
        GtkWidget *root = GTK_WIDGET (gtk_widget_get_root (GTK_WIDGET (user_data_pointer)));
        parent_window = root ? root : GTK_WIDGET (user_data_pointer);
#else
        parent_window = gtk_widget_get_toplevel (GTK_WIDGET (user_data_pointer));
#endif
    }
    /* Guard checks */
    if (editor_dialog_is_active ()) { return TRUE; }
    /* SANDBOX S1 FIX: the halt gate used to early-return HERE — which
     * skipped input polling, camera and dispatch while frozen. That
     * nailed the player view down AND starved the latch consumers
     * (simulation_input_dispatch is what clears p_key_pressed), so a
     * frozen engine could never un-freeze: P locked the whole engine.
     * Freeze semantics now: the WORLD is frozen — input, camera, menus,
     * terminal and overlay stay alive. The gate sits with the physics
     * loop below; the terminal halt/sleep commands share these
     * semantics. */
    /* Mode watch */
    static bool a3_previous_debug_mode_state = false;
    static bool a3_debug_mode_watch_ready = false;
    if (!a3_debug_mode_watch_ready) {
        a3_debug_mode_watch_ready = true;
        a3_previous_debug_mode_state = main_inputs.is_debug_mode_active;
    } else if (main_inputs.is_debug_mode_active != a3_previous_debug_mode_state) {
        a3_previous_debug_mode_state = main_inputs.is_debug_mode_active;
        debug_terminal_sync_mode ();
    }
    /* Change-rate keys (Left/Right) REMOVED: pre-dialog relics. Rates are
     * config values now (ui.change_rate_game/debug via menu 6/terminal). */
    /* Status dir + frame timer */
    static int status_dir_checked = 0;
    if (!status_dir_checked) {
        mkdir ("status", 0755);
        status_dir_checked = 1;
    } frame_timer_update (&main_timer);
    float frame_delta_time = main_timer.delta_time;
    debug_last_frame_time = frame_delta_time;
    /* Drain locked-pointer relative deltas before the camera reads them.
     * The Wayland lock suppresses GTK motion events, so this must not wait
     * for on_mouse_movements(). */
    input_control_poll_locked_mouse ();
    /* Camera + character. An attached ecosystem may own the first-person
     * camera (PotatoWorld); its view hook then drives movement/collision and
     * the sandbox camera tick must not also integrate the camera this frame. */
    if (!mpe_ecosystem_view_tick (physics_world_get_primary (), frame_delta_time)) {
        simulation_camera_tick (frame_delta_time);
    }
    /* Input dispatch (mouse/keyboard bindings, menus, spawn) */
    /* NOTE: input dispatch still inline for now — extract in next pass */
    simulation_input_dispatch (parent_window);
    /* F310 gamepad: the single robot controller. Polls and commands
     * ftc-fleet robot 0 mecanum before the tick (commands persist through
     * the fleet pre_step). Silent no-op without bundle, pad, or robot. */
    gamepad_drive_tick ();
    /* FTC chase/robot-centric camera: re-targets the free camera onto
     * robot 0 while `ftc view 1|2` is active (no-op otherwise). */
    ftc_view_tick (frame_delta_time);
    /* Purple predicted-shot polyline: forward-simulates the carried ball's
     * flight (bounces included) on a private world. CPU only — the renderer
     * uploads/draws the points. No-op with no robot, no ball or no bundle. */
    ftc_traj_update (frame_delta_time);
    /* Joint watchdog: event-driven mount/tilt/NaN evidence for live
     * "wheel snapped" reports (see gamepad_drive.h). */
    ftc_watchdog_tick ();
    /* Menu handling */
    simulation_menu_dispatch (parent_window);
    editor_update_menus (parent_window);
    config_menu_update (parent_window);
    /* THE PHYSICS LOOP — and the ONLY thing the freeze gates. */
    if (!physics_halt_tick_update ()) {
        simulation_physics_tick (frame_delta_time);
        /* SANDBOX S3: sample the selected body's position once per
         * SIMULATED tick — a frozen world never grows its trail, and
         * each O frame-step extends it by exactly one point. */
        trail_note_tick ();
    }
    /* Post-physics bookkeeping */
    gtk_widget_queue_draw (GTK_WIDGET (user_data_pointer));
    int a3_sleeping_object_count = 0;
    for (int sleep_count_index = 0; sleep_count_index < (physics_world_get_primary () -> body_count);
         sleep_count_index++) {
        /* FIX-AUDIT-DESPOT: exclude statics (mirrors the awake branch in
         * long_run_validation_evaluate): floor slabs are neither awake nor
         * asleep, and counting them here inflated sleeping vs the report. */
        if ((physics_world_get_primary () -> bodies) [sleep_count_index].is_sleeping &&
            !(physics_world_get_primary () -> bodies) [sleep_count_index].static_state) {
            a3_sleeping_object_count++;
        }
    } debug_last_sleeping_object_count = a3_sleeping_object_count;
    debug_last_object_count = (physics_world_get_primary () -> body_count);
    long_run_validation_tick_update ();
    overlay_update ();
    return TRUE;
} /* a3_positional_depenetration_pass now lives in physics/depenetration.c. */
