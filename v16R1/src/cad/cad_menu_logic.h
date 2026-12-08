/* MIG WP8: HEADLESS CAD menu logic — the numeric pages' source of truth.
 *
 * This brick is model-only: it maps a plain ASCII key to an action, applies
 * that action through cad_editor.h, and renders the page/status text. It
 * knows nothing about GTK, input_status, event_log, or which window owns
 * the design, so the same code is compiled into the engine (via the thin
 * ui_input/cad_menus.c wrapper) and into the headless suite (MPE_TEST_CORE).
 *
 * Pages: 7 selection/placement, 8 add/transform, 9 group/clipboard.
 * 0 = close, 7/8/9 = page switch in EVERY page (never an action), so the
 * key that opens a page can never be immediately re-read as an action.
 */
#ifndef cad_menu_logic_h
#define cad_menu_logic_h

#include "cad_editor.h"
#include <stddef.h>

#define CAD_MENU_PAGE_SELECTION 7
#define CAD_MENU_PAGE_ADD       8
#define CAD_MENU_PAGE_GROUP     9

/* Minimum buffer for the full derived analysis readout. Smaller buffers
 * refuse with cad_bad_arg so a UI label can never show a half report. */
#define CAD_MENU_REPORT_MIN_CAP 320

typedef enum {
    CAD_MENU_ACTION_NONE = 0,
    /* navigation (valid in every page) */
    CAD_MENU_CLOSE,
    CAD_MENU_PAGE_SELECT_ACTION,
    CAD_MENU_PAGE_ADD_ACTION,
    CAD_MENU_PAGE_GROUP_ACTION,
    /* page 7 */
    CAD_MENU_SEL_NEXT,
    CAD_MENU_SEL_PREV,
    CAD_MENU_SEL_CLEAR,
    CAD_MENU_SEL_DELETE,
    CAD_MENU_SEL_DUPLICATE,
    CAD_MENU_SEL_PLACE_ORIGIN,
    CAD_MENU_MOVE_NEG_X, CAD_MENU_MOVE_POS_X,
    CAD_MENU_MOVE_NEG_Y, CAD_MENU_MOVE_POS_Y,
    CAD_MENU_MOVE_NEG_Z, CAD_MENU_MOVE_POS_Z,
    /* page 8 */
    CAD_MENU_ADD_SPHERE,
    CAD_MENU_ADD_CUBE,
    CAD_MENU_ADD_CYLINDER,
    CAD_MENU_MIRROR_X,
    CAD_MENU_ALIGN_MIN_X,
    CAD_MENU_ALIGN_MAX_X,
    CAD_MENU_ALIGN_CENTER_X,
    CAD_MENU_DISTRIBUTE_X,
    /* page 9 */
    CAD_MENU_UNDO,
    CAD_MENU_REDO,
    CAD_MENU_GROUP,
    CAD_MENU_UNGROUP,
    CAD_MENU_COPY,
    CAD_MENU_PASTE,
    CAD_MENU_MEASURE,
    CAD_MENU_SET_DENSITY,
    CAD_MENU_GROUP_JOIN_PREV,
    CAD_MENU_SNAP_ALL,
    /* Phase 2: selection UI, flags, modes and richer transforms */
    CAD_MENU_SEL_ALL,
    CAD_MENU_SEL_FILTER_VISIBLE,
    CAD_MENU_SEL_FILTER_UNLOCKED,
    CAD_MENU_SEL_FILTER_GROUP,
    CAD_MENU_SEL_FILTER_MATERIAL,
    CAD_MENU_SEL_FILTER_VOID,
    CAD_MENU_TOGGLE_VISIBLE,
    CAD_MENU_TOGGLE_LOCKED,
    CAD_MENU_ORTHO_TOGGLE,
    CAD_MENU_VIEW_ISO,
    CAD_MENU_VIEW_FRONT,
    CAD_MENU_VIEW_BACK,
    CAD_MENU_VIEW_LEFT,
    CAD_MENU_VIEW_RIGHT,
    CAD_MENU_VIEW_TOP,
    CAD_MENU_VIEW_BOTTOM,
    CAD_MENU_SCALE_UP,
    CAD_MENU_SCALE_DOWN,
    CAD_MENU_ROTATE_X,
    CAD_MENU_ROTATE_Y,
    CAD_MENU_ROTATE_Z,
    /* analysis verbs surfaced in the Phase 2 numeric rows; the Phase 3
     * parameterized tool helpers are declared below */
    CAD_MENU_MEASURE_BOUNDS,
    CAD_MENU_MEASURE_MASS,
    CAD_MENU_MEASURE_VOLUME,
    CAD_MENU_MEASURE_GAP
} cad_menu_action;

/* ASCII key (`'1'`..`'9'`, `'0'`, lowercase letters) → action for `page`.
 * Returns CAD_MENU_ACTION_NONE for an unbound key. Page-switch keys are
 * resolved before any page action, so 7/8/0 can never double-fire. */
cad_menu_action cad_menu_action_for_key (int page, int key);

/* Page reached by a navigation action: 0 for CLOSE, the page number for
 * page switches, -1 for every other action. */
int cad_menu_navigation_page (cad_menu_action action);

/* Apply `action` to `design`. Status is a short human line (safe for an
 * event log); rc is a cad_err code, or cad_ok for navigation actions.
 * Unknown actions return cad_bad_arg and write no status. */
int cad_menu_apply (cad_design *design, cad_menu_action action,
                    char *status, size_t cap);

/* Canonical page text, byte-for-byte, for menus/status overlays. */
void cad_menu_describe (int page, char *buf, size_t cap);

/* Keep `selected` legal after adds/deletes. Returns the selected index. */
int cad_menu_settle_selection (cad_design *design);

/* ---- Phase 3: parameterized authoring tools + derived readout ---------
 * The numeric pages bind fixed rows; these helpers take their numbers from
 * the caller (the GTK tool group) but keep the verb choice, status text and
 * refusal semantics HERE, in the headless truth. The GUI supplies numbers
 * only and never reimplements a subtract or an analysis formula.
 *
 * Both subtract tools target one existing cube by explicit index; a negative
 * or out-of-range index is refused (cad_bad_index). They delegate to the
 * existing cad_subtract_* verbs, so lock/type/containment/capacity refusals
 * are write-on-success and consume no undo slot. Status is a single event-
 * log-safe line ending in `rc=<cad_err>`.
 */
int cad_menu_tool_subtract_box (cad_design *design, int target,
                                vector3 center, vector3 half_extensions,
                                char *status, size_t cap);
int cad_menu_tool_subtract_sphere (cad_design *design, int target,
                                   vector3 center, float radius,
                                   char *status, size_t cap);

/* Pure formatter over cad_measure_*. No design mutation, no undo slot, no
 * persisted field: bounds centre/extents, signed mass/volume, X gap and
 * centre distance for parts 0/1 (n/a for fewer than two parts). Two calls
 * on an unchanged design are byte-identical. Refuses cap below
 * CAD_MENU_REPORT_MIN_CAP. */
int cad_menu_analysis_report (const cad_design *design, char *buf, size_t cap);

#endif /* cad_menu_logic_h */
