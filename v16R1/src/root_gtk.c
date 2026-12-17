#include <gtk/gtk.h>
#include <stdio.h>
#include "mpe_engine.h"
#include "core/long_run_validation.h"
#include "core/mpe_diag.h"
#include "core/mpe_loader.h"
#include "ecosystem/mpe_ecosystem.h"
#include "ui_input/mouse_lock.h"
camera main_camera_fov;
input_status main_inputs;
static guint physics_timeout_id = 0;
GtkWidget *g_gl_area = NULL;
#ifdef MPE_GTK4
/* ====================== GTK4 PATH ====================== */
/* Forward: GTK4 needs GtkApplication; keep physics/error handling identical. */
static GtkApplication *mpe_app = NULL;
static void on_main_window_destroy_gtk4 (GtkWidget *widget, gpointer user_data) {
    (void) widget;
    (void) user_data;
    if (physics_timeout_id) {
        g_source_remove (physics_timeout_id);
        physics_timeout_id = 0;
    } render_cleanup ();
    physics_world_cleanup (physics_world_get_primary ());
    if (mpe_app) { g_application_quit (G_APPLICATION (mpe_app)); }
}
static void when_realised (GtkGLArea *gl_area_widget) {
    printf ("[GTK4] when_realised called\n");
    if (gtk_gl_area_get_error (gl_area_widget) != NULL) {
        printf ("[GTK4] gl_area error: %s\n", gtk_gl_area_get_error (gl_area_widget) -> message);
        return;
    } gtk_gl_area_make_current (gl_area_widget);
    printf ("[GTK4] glMakeCurrent ok, init GL\n");
    glEnable (GL_DEPTH_TEST);
    render_init ();
    printf ("[GTK4] render_init done\n");
    scene_init_default ();
    printf ("[GTK4] scene_init done, bodies=%d\n", physics_world_get_primary () -> body_count);
}
static gboolean on_rendered (GtkGLArea *gl_area_widget, GdkGLContext *gl_context_data) {
    (void) gl_context_data;
    /* GTK4: get_width/height + scale factor. No allocated_* deprecation. */
    int scale = gtk_widget_get_scale_factor (GTK_WIDGET (gl_area_widget));
    int w = gtk_widget_get_width (GTK_WIDGET (gl_area_widget)) * scale;
    int h = gtk_widget_get_height (GTK_WIDGET (gl_area_widget)) * scale;
    if ((w <= 0) || (h <= 0)) { return TRUE; }
    // printf("[GTK4] on_rendered %dx%d\n", w, h);
    render_scene_current (w, h);
    return TRUE;
} /* GTK4: use input_control.c full handlers directly. */
/* PotatoWorld auto-load: bring the voxel ecosystem up at startup so the
 * user can drop straight into Minecraft-style first-person play with
 * `potatoworld enter` (debug terminal: 0 = debug mode, 1 = terminal).
 * Must run AFTER physics_world_init() (which detaches live modules during
 * its cleanup) and after config/camera init. Failure is non-fatal: the
 * sandbox engine runs normally and the terminal command can retry.
 * MPE_NO_POTATOWORLD=1 opts out. Paths are CWD-relative + jailed to
 * ecosystem/ by the loader, so the engine must run from v16R1/src. */
static void mpe_autoload_potatoworld (void) {
    if (getenv ("MPE_NO_POTATOWORLD")) {
        printf ("[potatoworld] auto-load disabled (MPE_NO_POTATOWORLD)\n");
        fflush (stdout);
        return;
    }
    char err [512] = {0};
    int rc = mpe_loader_load ("ecosystem/potatoworld/potatoworld_ecosystem.so", err, sizeof (err));
    if (rc != 0) {
        fprintf (stderr, "[potatoworld] WARNING: auto-load failed (rc=%d)%s%s\n",
                 rc, err [0] ? ": " : "", err [0] ? err : "");
        fprintf (stderr, "[potatoworld] build it with `make potatoworld_ecosystem.so` and "
                         "run the engine from v16R1/src, or load it by hand in the debug "
                         "terminal: mod load ecosystem/potatoworld/potatoworld_ecosystem.so\n");
        return;
    }
    if (mpe_ecosystem_attach (physics_world_get_primary (), "potatoworld") != 0) {
        fprintf (stderr, "[potatoworld] WARNING: bundle loaded but attach failed; "
                         "try in the debug terminal: eco attach potatoworld\n");
        return;
    }
    printf ("[potatoworld] loaded + attached (voxel world ready)\n");
    printf ("[potatoworld] to play: press 0 (debug mode), 1 (terminal), then "
            "`potatoworld enter` — click the viewport to lock the mouse\n");
    fflush (stdout);
    /* MPE_POTATOWORLD_ENTER=1: drop straight into the first-person view at
     * startup (showcase/testing; normal play uses `potatoworld enter`). */
    if (getenv ("MPE_POTATOWORLD_ENTER")) {
        physics_world *w = physics_world_get_primary ();
        const mpe_ecosystem_desc_t *d = mpe_ecosystem_find ("potatoworld");
        void *st = d ? mpe_ecosystem_state (w, "potatoworld") : NULL;
        char *enter_argv [] = {(char *) "enter"};
        if (d && d -> command && st && d -> command (st, 1, enter_argv) == 0) {
            printf ("[potatoworld] MPE_POTATOWORLD_ENTER: first-person view active\n");
        } else {
            fprintf (stderr, "[potatoworld] WARNING: MPE_POTATOWORLD_ENTER set but enter failed\n");
        }
        fflush (stdout);
    }
}
static void app_activate (GApplication *app, gpointer user_data) {
    (void) user_data;
    setvbuf (stdout, NULL, _IONBF, 0);
    setvbuf (stderr, NULL, _IONBF, 0);
    printf ("[GTK4] app_activate\n");
    fflush (stdout);
    /* Bind the Wayland managers before the event loop starts handling input.
     * The GTK4 path previously reached this lazily on the first click, which
     * meant a wl_display_roundtrip() ran inside a GTK pointer handler. The
     * GTK3 path below already had this call; the live GTK4 path did not. */
    mouse_lock_init ();
    /* DESPOT-2026-09-29: config first, scene second.
     *
     * when_realised() below calls scene_init_default(), and body materials are
     * stamped from g_cfg at construction time. when_realised is a GL-area
     * callback and can run BEFORE app_activate() finishes, so the scene used to
     * be built against a zeroed g_cfg: every default object got zero friction
     * and zero restitution, permanently. That is the "endless rolling /
     * spinning like a cartoon" and "bounce from nothing to violent" report, and
     * the reason F10's runtime-spawned region was the one place that behaved.
     *
     * mpe_config_ensure_ready() is now also called from scene_init_default() and
     * from every rigidbody_initialisation_*(), so the ordering is now safe by
     * construction rather than by discipline. This call keeps the startup log
     * honest about what happens first. */
    mpe_config_ensure_ready ();
    event_log_init ();
    if (mpe_config_load ("status/engine.cfg")) {
        printf ("[config] loaded status/engine.cfg\n");
        fflush (stdout);
    } else {
        printf ("[config] defaults active (no saved config)\n");
        fflush (stdout);
    } printf ("MPE %s (GTK4)\n", a3_version_string);
    fflush (stdout);
    physics_world_init (physics_world_get_primary ());
    initialize_camera (&main_camera_fov, (vector3) {0.0f, 20.0f, 50.0f});
    initialize_input (&main_inputs);
    mpe_autoload_potatoworld ();
    GtkWidget *main_window = gtk_application_window_new (GTK_APPLICATION (app));
    {
        /* Window title derives from the version macro (never a stale
         * hardcoded tag). */
        char mpe_window_title [128];
        snprintf (mpe_window_title, sizeof (mpe_window_title), "MPE %s — GTK4", a3_version_string);
        gtk_window_set_title (GTK_WINDOW (main_window), mpe_window_title);
    } gtk_window_set_default_size (GTK_WINDOW (main_window), 1280, 720);
    g_signal_connect (main_window, "destroy", G_CALLBACK (on_main_window_destroy_gtk4), NULL);
    GtkWidget *gl_area_widget = gtk_gl_area_new ();
    g_gl_area = gl_area_widget;
    gtk_gl_area_set_has_depth_buffer (GTK_GL_AREA (gl_area_widget), TRUE);
    gtk_gl_area_set_allowed_apis (GTK_GL_AREA (gl_area_widget), GDK_GL_API_GL);
    g_signal_connect (gl_area_widget, "render", G_CALLBACK (on_rendered), NULL);
    g_signal_connect (gl_area_widget, "realize", G_CALLBACK (when_realised), NULL);
    /* Keyboard controllers — direct to input_control.c full handlers */
    GtkEventController *key_ctrl = gtk_event_controller_key_new ();
    g_signal_connect (key_ctrl, "key-pressed", G_CALLBACK (on_keypress), &main_inputs);
    g_signal_connect (key_ctrl, "key-released", G_CALLBACK (on_key_released), &main_inputs);
    gtk_widget_add_controller (main_window, key_ctrl);
    /* Mouse motion controller on the GL area for proper cursor tracking */
    GtkEventController *motion_ctrl = gtk_event_controller_motion_new ();
    g_signal_connect (motion_ctrl, "motion", G_CALLBACK (on_mouse_movements), &main_inputs);
    gtk_widget_add_controller (gl_area_widget, motion_ctrl);
    /* Click gesture on the GL area for mouse lock */
    GtkGesture *click = gtk_gesture_click_new ();
    gtk_gesture_single_set_button (GTK_GESTURE_SINGLE (click), 0);
    g_signal_connect (click, "pressed", G_CALLBACK (on_button_press), &main_inputs);
    g_signal_connect (click, "released", G_CALLBACK (on_button_release), &main_inputs);
    gtk_widget_add_controller (gl_area_widget, GTK_EVENT_CONTROLLER (click));
    /* Focus controller on the GL area */
    GtkEventController *focus_ctrl = gtk_event_controller_focus_new ();
    g_signal_connect (focus_ctrl, "leave", G_CALLBACK (on_focus_out), &main_inputs);
    gtk_widget_add_controller (gl_area_widget, focus_ctrl);
    GtkWidget *ui_overlay_layout = overlay_initialise (gl_area_widget);
    gtk_window_set_child (GTK_WINDOW (main_window), ui_overlay_layout);
    gtk_widget_set_can_focus (main_window, TRUE);
    gtk_widget_grab_focus (main_window);
    physics_timeout_id = g_timeout_add (16, physics_step_increment, gl_area_widget);
    frame_timer_init (&main_timer);
    gtk_window_present (GTK_WINDOW (main_window));
} /* Keep old main_algorithm for source compat but route through GApplication. */
int main_algorithm (int argc, char *argv []) {
    mpe_app = gtk_application_new ("org.mpe.engine", G_APPLICATION_DEFAULT_FLAGS);
    g_signal_connect (mpe_app, "activate", G_CALLBACK (app_activate), NULL);
    int status = g_application_run (G_APPLICATION (mpe_app), argc, argv);
    g_object_unref (mpe_app);
    mpe_app = NULL;
    /* DESPOT-2026-10-04: never publish torture as the next boot's defaults.
     * A mid-F11 window close used to exit-save tortured g_cfg straight over
     * the clean engine.cfg (the 2026-10-04 Tom-and-Jerry incident). Restore
     * first, save guarded second, and report a failed save honestly. */
    long_run_validation_cancel_restore ();
    if (mpe_config_save_guarded ("status/engine.cfg")) { printf ("[config] saved status/engine.cfg\n"); } else {
        fprintf (stderr, "[config] exit save FAILED or refused (torture live); clean file untouched\n");
    } return status;
}
int main (int argc, char *argv []) {return main_algorithm (argc, argv);}
#else /* ====================== GTK3 PATH (unchanged) ====================== */
static void on_main_window_destroy (GtkWidget *widget, gpointer user_data) {
    (void) widget;
    (void) user_data;
    if (physics_timeout_id) {
        g_source_remove (physics_timeout_id);
        physics_timeout_id = 0;
    } render_cleanup ();
    physics_world_cleanup (physics_world_get_primary ());
    gtk_main_quit ();
} // On Call
static void when_realised_GTK3 (GtkGLArea *gl_area_widget) {
    if (gtk_gl_area_get_error (gl_area_widget) != NULL) { return; }
    gtk_gl_area_make_current (gl_area_widget);
    // Init OpenGL Status
    glEnable (GL_DEPTH_TEST); // Test Depth Signal
    render_init ();
    // Scene Init (On Realize)
    scene_init_default ();
} // On render: Screen Make
static gboolean on_rendered_GTK3 (GtkGLArea *gl_area_widget, GdkGLContext *gl_context_data) {
    (void) gl_context_data;
    int screen_scale_factor = gtk_widget_get_scale_factor (GTK_WIDGET (gl_area_widget));
    int widget_width = gtk_widget_get_allocated_width (GTK_WIDGET (gl_area_widget)) * screen_scale_factor;
    int widget_height = gtk_widget_get_allocated_height (GTK_WIDGET (gl_area_widget)) * screen_scale_factor;
    if ((widget_width <= 0) || (widget_height <= 0)) { return TRUE; }
    render_scene_current (widget_width, widget_height);
    return TRUE;
} int main_algorithm (int argc, char *argv []);
int main_algorithm (int argc, char *argv []) {
    /* DESPOT-2026-09-29: THIS LINE WAS THE MOUSE LOCK BUG.
     *
     * `g_setenv("GDK_BACKEND", "x11", TRUE)` forced the X11 backend, so the
     * GTK4 engine never ran on native Wayland at all -- it went through
     * XWayland. The "force X11 because mouse lock is broken on Wayland"
     * workaround from the GTK3 era was never removed when the port happened;
     * it was carried forward and quietly became the reason mouse lock could
     * not be fixed, because every Wayland-side fix was dead code behind it.
     *
     * Both the forced x11 and the dead Wayland path then explain the whole
     * reported behaviour exactly:
     *
     *   - WINDOWED: X11 re-centring only happens on a motion event, and motion
     *     events stop once the cursor leaves the window. So the warp never
     *     fires, the cursor leaves, and the camera freezes: "the mouse exits
     *     after too much movement". Nothing is wrong with the warp; it simply
     *     cannot rescue a cursor that has already left.
     *   - FULLSCREEN: the window covers the whole screen, so the cursor cannot
     *     leave and the warp keeps working. It only degrades at the screen
     *     edges, which is the residual up/left/right/down asymmetry.
     *
     * The backend is now chosen by GDK: native Wayland when WAYLAND_DISPLAY is
     * set, X11 otherwise. Both paths are implemented and tested, so neither is
     * a fallback hack any more. */
    gtk_init (&argc, &argv);
    /* Bind the Wayland globals ONCE here, at startup. Doing it lazily on the
     * first click needed a wl_display_roundtrip() from inside a GTK handler,
     * which re-enters GDK's own event delivery. No-op on X11. */
    mouse_lock_init ();
    mpe_config_ensure_ready (); /* was mpe_config_init(): must precede the scene */
    event_log_init (); /* MPE_TASK_V15R2_EVENT_LOG_INIT */
    mpe_diag_init (); /* diagnostics ring + per-source totals; must precede the first emit */
    /* MPE_TASK_34_CONFIG_LOAD_BEGIN */
    if (mpe_config_load ("status/engine.cfg")) { printf ("[config] loaded status/engine.cfg\n"); } else { printf ("[config] defaults active (no saved config)\n"); }
    /* MPE_TASK_34_CONFIG_LOAD_END */
    printf ("MPE %s\n", a3_version_string); /* A3_PATCH_41_FINAL_VALIDATION */
    /* Primary simulation world owns all sim state (bodies, joints,
     * caches, scratch). Scene code assumes it initialized. */
    physics_world_init (physics_world_get_primary ());
    // Camera Init
    initialize_camera (&main_camera_fov, (vector3) {0.0f, 20.0f, 50.0f});
    initialize_input (&main_inputs);
    // Widgeting
    GtkWidget *main_window = gtk_window_new (GTK_WINDOW_TOPLEVEL);
    {
        /* Window title derives from the version macro (never a stale
         * hardcoded tag). */
        char mpe_window_title [128];
        snprintf (mpe_window_title, sizeof (mpe_window_title), "MPE %s", a3_version_string);
        gtk_window_set_title (GTK_WINDOW (main_window), mpe_window_title);
    } g_signal_connect (main_window, "destroy", G_CALLBACK (on_main_window_destroy), NULL);
    GtkWidget *gl_area_widget = gtk_gl_area_new ();
    gtk_gl_area_set_has_depth_buffer (GTK_GL_AREA (gl_area_widget), TRUE);
    // Keyboard and Mouse Events
    gtk_widget_add_events (main_window, GDK_KEY_PRESS_MASK | GDK_KEY_RELEASE_MASK | GDK_POINTER_MOTION_MASK |
                                            GDK_BUTTON_PRESS_MASK | GDK_BUTTON_RELEASE_MASK);
    // Signalling
    g_signal_connect (gl_area_widget, "render", G_CALLBACK (on_rendered_GTK3), NULL);
    g_signal_connect (gl_area_widget, "realize", G_CALLBACK (when_realised_GTK3), NULL);
    g_signal_connect (main_window, "key-press-event", G_CALLBACK (on_keypress), &main_inputs);
    g_signal_connect (main_window, "key-release-event", G_CALLBACK (on_key_released), &main_inputs);
    g_signal_connect (main_window, "focus-out-event", G_CALLBACK (on_focus_out), &main_inputs);
    g_signal_connect (gl_area_widget, "focus-out-event", G_CALLBACK (on_focus_out), &main_inputs);
    g_signal_connect (main_window, "motion-notify-event", G_CALLBACK (on_mouse_movements), NULL);
    g_signal_connect (main_window, "button-press-event", G_CALLBACK (on_button_press), &main_inputs);
    g_signal_connect (main_window, "button-release-event", G_CALLBACK (on_button_release), &main_inputs);
    // Add Objects
    GtkWidget *ui_overlay_layout = overlay_initialise (gl_area_widget);
    gtk_container_add (GTK_CONTAINER (main_window), ui_overlay_layout);
    // Focus and Event Catching
    gtk_widget_set_can_focus (main_window, TRUE);
    gtk_widget_grab_focus (main_window);
    // Physics Step Loop (16ms)
    physics_timeout_id = g_timeout_add (16, physics_step_increment, gl_area_widget);
    // Show Window
    gtk_widget_show_all (main_window);
    gtk_widget_grab_focus (main_window);
    frame_timer_init (&main_timer);
    gtk_main ();
    /* MPE_TASK_34_CONFIG_SAVE_BEGIN */
    /* DESPOT-2026-10-04: same torture guard as the GTK4 exit (see above). */
    long_run_validation_cancel_restore ();
    if (mpe_config_save_guarded ("status/engine.cfg")) { printf ("[config] saved status/engine.cfg\n"); } else { fprintf (stderr, "[config] exit save FAILED or refused (torture live); clean file untouched\n"); }
    /* MPE_TASK_34_CONFIG_SAVE_END */
    return 0;
}
int main (int argc, char *argv []) {
    main_algorithm (argc, argv);
    return 0;
}
#endif /* MPE_GTK4 / GTK3 */
