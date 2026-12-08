/* MIG WP8: CAD editor menus — the input/GUI edge of cad_menu_logic.c.
 *
 * Page-driven numeric menus on 7/8/9: 7 selection, 8 add/transform,
 * 9 group/clipboard. 0 closes from anywhere and 7/8/9 switch pages from
 * anywhere, so an opening key is never re-read as an action. The design
 * is always the CAD window's own model (cad_window_design()) — this TU
 * owns no design, no clipboard and no undo state.
 */
#include "../mpe_engine.h" /* editor_dialog_is_active, main_inputs */
#include "input_control.h" /* main_inputs */
#include "cad_menus.h"
#include "cad_window.h"
#include "../cad/cad_menu_logic.h"
#include "../core/event_log.h"
#include <gdk/gdkkeysyms.h>
#include <ctype.h>

/* GDK keysym → the plain ASCII key the headless menu logic binds. Latin-1
 * keysyms are their ASCII byte; everything else is unbound. */
static int cad_menu_ascii_key (int keyval) {
    if (keyval >= GDK_KEY_0 && keyval <= GDK_KEY_9) {
        return '0' + (keyval - GDK_KEY_0);
    }
    if ((keyval >= 'A' && keyval <= 'Z') || (keyval >= 'a' && keyval <= 'z')) {
        return tolower (keyval);
    }
    return -1;
}

static void cad_menu_publish (const char *text) {
    if (!text || !*text) { return; }
    event_log_push (0, "CAD menu: %s", text);
}

bool cad_menus_set_level (int level) {
    if (level != 0 && level != CAD_MENU_PAGE_SELECTION &&
        level != CAD_MENU_PAGE_ADD && level != CAD_MENU_PAGE_GROUP) {
        return false;
    }
    if (level != 0 && (!cad_window_active () || !cad_window_design ())) {
        return false; /* no private design: the window owns the model */
    }
    if (main_inputs.cad_menu_level == level) { return false; }
    main_inputs.cad_menu_level = level;
    if (level == 0) {
        event_log_push (0, "CAD menu: closed");
    } else {
        cad_menu_settle_selection (cad_window_design ());
        cad_window_refresh_panels ();
        char text [512];
        cad_menu_describe (level, text, sizeof (text));
        cad_menu_publish (text);
    }
    return true;
}

bool cad_menus_key_press (int keyval) {
    int level = main_inputs.cad_menu_level;
    if ((level == 0) || editor_dialog_is_active () ||
        !cad_window_active () || !cad_window_design ()) {
        return false;
    }
    int key = cad_menu_ascii_key (keyval);
    if (key < 0) { return true; } /* the open menu owns the keyboard */

    cad_menu_action action = cad_menu_action_for_key (level, key);
    if (action == CAD_MENU_ACTION_NONE) { return true; }

    int next = cad_menu_navigation_page (action);
    if (next >= 0) {
        cad_menus_set_level (next);
        return true;
    }

    (void) cad_menus_apply_action (action);
    return true;
}

static bool cad_menu_is_view_action (cad_menu_action action) {
    switch (action) {
        case CAD_MENU_VIEW_ISO:
        case CAD_MENU_VIEW_FRONT:
        case CAD_MENU_VIEW_BACK:
        case CAD_MENU_VIEW_LEFT:
        case CAD_MENU_VIEW_RIGHT:
        case CAD_MENU_VIEW_TOP:
        case CAD_MENU_VIEW_BOTTOM:
        case CAD_MENU_ORTHO_TOGGLE:
            return true;
        default:
            return false;
    }
}

bool cad_menus_apply_action (cad_menu_action action) {
    if (!cad_window_active () || !cad_window_design ()) { return false; }
    char status [512];
    const int rc = cad_menu_apply (cad_window_design (), action,
                                   status, sizeof (status));
    if (cad_menu_is_view_action (action)) {
        cad_window_sync_view_state ();
    }
    cad_window_refresh_panels ();
    if (status [0]) {
        cad_window_report (status, rc != cad_ok);
        cad_menu_publish (status);
    }
    return rc == cad_ok;
}
