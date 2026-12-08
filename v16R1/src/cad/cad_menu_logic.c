/* MIG WP8: headless CAD menu logic. See cad_menu_logic.h. */
#include "cad_menu_logic.h"
#include <stdio.h>
#include <string.h>

static int page_valid (int page) {
    return (page == CAD_MENU_PAGE_SELECTION) ||
           (page == CAD_MENU_PAGE_ADD) ||
           (page == CAD_MENU_PAGE_GROUP);
}

cad_menu_action cad_menu_action_for_key (int page, int key) {
    /* Navigation is resolved FIRST and identically in every page. The
     * key that opens page N can never be re-read as an action on page N. */
    if (key == '0') { return CAD_MENU_CLOSE; }
    if (key == '7') { return CAD_MENU_PAGE_SELECT_ACTION; }
    if (key == '8') { return CAD_MENU_PAGE_ADD_ACTION; }
    if (key == '9') { return CAD_MENU_PAGE_GROUP_ACTION; }
    if (!page_valid (page)) { return CAD_MENU_ACTION_NONE; }

    if (page == CAD_MENU_PAGE_SELECTION) {
        switch (key) {
            case '1': return CAD_MENU_SEL_NEXT;
            case '2': return CAD_MENU_SEL_PREV;
            case '3': return CAD_MENU_SEL_CLEAR;
            case '4': return CAD_MENU_SEL_DELETE;
            case '5': return CAD_MENU_SEL_DUPLICATE;
            case '6': return CAD_MENU_SEL_PLACE_ORIGIN;
            case 'g': return CAD_MENU_MOVE_NEG_X;
            case 'h': return CAD_MENU_MOVE_POS_X;
            case 'j': return CAD_MENU_MOVE_NEG_Y;
            case 'k': return CAD_MENU_MOVE_POS_Y;
            case 'u': return CAD_MENU_MOVE_NEG_Z;
            case 'i': return CAD_MENU_MOVE_POS_Z;
            case 'a': return CAD_MENU_SEL_ALL;
            case 'v': return CAD_MENU_SEL_FILTER_VISIBLE;
            case 'n': return CAD_MENU_SEL_FILTER_UNLOCKED;
            case 'm': return CAD_MENU_SEL_FILTER_MATERIAL;
            case 'o': return CAD_MENU_SEL_FILTER_VOID;
            case 'b': return CAD_MENU_SEL_FILTER_GROUP; /* by group */
            case 't': return CAD_MENU_TOGGLE_VISIBLE;
            case 'l': return CAD_MENU_TOGGLE_LOCKED;
            default:  return CAD_MENU_ACTION_NONE;
        }
    }
    if (page == CAD_MENU_PAGE_ADD) {
        switch (key) {
            case '1': return CAD_MENU_ADD_SPHERE;
            case '2': return CAD_MENU_ADD_CUBE;
            case '3': return CAD_MENU_ADD_CYLINDER;
            case '4': return CAD_MENU_MIRROR_X;
            case '5': return CAD_MENU_ALIGN_MIN_X;
            case '6': return CAD_MENU_ALIGN_MAX_X;
            case 'q': return CAD_MENU_ALIGN_CENTER_X;
            case 'w': return CAD_MENU_DISTRIBUTE_X;
            case 'e': return CAD_MENU_ROTATE_X;
            case 'r': return CAD_MENU_ROTATE_Y;
            case 't': return CAD_MENU_ROTATE_Z;
            case 'y': return CAD_MENU_SCALE_UP;
            case 'u': return CAD_MENU_SCALE_DOWN;
            default:  return CAD_MENU_ACTION_NONE;
        }
    }
    switch (key) {
        case '1': return CAD_MENU_UNDO;
        case '2': return CAD_MENU_REDO;
        case '3': return CAD_MENU_GROUP;
        case '4': return CAD_MENU_UNGROUP;
        case '5': return CAD_MENU_COPY;
        case '6': return CAD_MENU_PASTE;
        case 'q': return CAD_MENU_MEASURE;
        case 'w': return CAD_MENU_SET_DENSITY;
        case 'e': return CAD_MENU_GROUP_JOIN_PREV;
        case 'r': return CAD_MENU_SNAP_ALL;
        case 'a': return CAD_MENU_MEASURE_BOUNDS;
        case 's': return CAD_MENU_MEASURE_MASS;
        case 'd': return CAD_MENU_MEASURE_VOLUME;
        case 'f': return CAD_MENU_MEASURE_GAP;
        case 'i': return CAD_MENU_VIEW_ISO;
        case 'j': return CAD_MENU_VIEW_FRONT;
        case 'k': return CAD_MENU_VIEW_TOP;
        case 'l': return CAD_MENU_VIEW_RIGHT;
        case 'o': return CAD_MENU_ORTHO_TOGGLE;
        default:  return CAD_MENU_ACTION_NONE;
    }
}

int cad_menu_navigation_page (cad_menu_action action) {
    switch (action) {
        case CAD_MENU_CLOSE:               return 0;
        case CAD_MENU_PAGE_SELECT_ACTION:  return CAD_MENU_PAGE_SELECTION;
        case CAD_MENU_PAGE_ADD_ACTION:     return CAD_MENU_PAGE_ADD;
        case CAD_MENU_PAGE_GROUP_ACTION:   return CAD_MENU_PAGE_GROUP;
        default:                           return -1;
    }
}

int cad_menu_settle_selection (cad_design *design) {
    if (!design) { return -1; }
    if (design -> count <= 0) {
        design -> selected = -1;
    } else if (design -> selected < 0 || design -> selected >= design -> count) {
        /* A verb needs a concrete target: pick the first part. SEL_CLEAR
         * is the only action that deliberately leaves -1 alone. */
        design -> selected = 0;
    }
    return design -> selected;
}

static void cad_menu_status (char *status, size_t cap, const char *what, int rc) {
    if (!status || cap == 0) { return; }
    snprintf (status, cap, "%s (rc=%d)", what, rc);
}

static int cad_menu_move (cad_design *design, int axis, float sign) {
    int sel = cad_menu_settle_selection (design);
    if (sel < 0) { return cad_bad_index; }
    vector3 delta = {0.0f, 0.0f, 0.0f};
    if (axis == 0) { delta.x = sign; }
    else if (axis == 1) { delta.y = sign; }
    else { delta.z = sign; }
    return cad_move (design, sel, delta);
}

int cad_menu_apply (cad_design *design, cad_menu_action action,
                    char *status, size_t cap) {
    if (status && cap > 0) { status [0] = '\0'; }
    if (cad_menu_navigation_page (action) >= 0) { return cad_ok; }
    if (!design) { return cad_null; }

    int sel, gid, rc, other;
    switch (action) {
        case CAD_MENU_SEL_NEXT:
            if (design -> count <= 0) { return cad_bad_index; }
            sel = design -> selected;
            /* From a cleared selection, next/prev select an END part, not
             * the part after an implicitly chosen first one. */
            return cad_select (design, (sel < 0 || sel >= design -> count)
                ? 0 : (sel + 1) % design -> count);
        case CAD_MENU_SEL_PREV:
            if (design -> count <= 0) { return cad_bad_index; }
            sel = design -> selected;
            return cad_select (design, (sel < 0 || sel >= design -> count)
                ? design -> count - 1 : (sel <= 0 ? design -> count - 1 : sel - 1));
        case CAD_MENU_SEL_CLEAR:
            /* Clear BOTH the active part and the explicit multi-selection. */
            return cad_select_clear (design);
        case CAD_MENU_SEL_DELETE:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            rc = cad_delete (design, sel);
            cad_menu_status (status, cap, "delete selected", rc);
            return rc;
        case CAD_MENU_SEL_DUPLICATE:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            rc = cad_duplicate (design, sel, (vector3) {0, 0, 0});
            if (rc == cad_ok) { cad_select (design, design -> count - 1); }
            cad_menu_status (status, cap, "duplicate at origin", rc);
            return rc;
        case CAD_MENU_SEL_PLACE_ORIGIN:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            rc = cad_set_position (design, sel, (vector3) {0, 0, 0});
            cad_menu_status (status, cap, "place selected at origin", rc);
            return rc;
        case CAD_MENU_MOVE_NEG_X: return cad_menu_move (design, 0, -1.0f);
        case CAD_MENU_MOVE_POS_X: return cad_menu_move (design, 0, 1.0f);
        case CAD_MENU_MOVE_NEG_Y: return cad_menu_move (design, 1, -1.0f);
        case CAD_MENU_MOVE_POS_Y: return cad_menu_move (design, 1, 1.0f);
        case CAD_MENU_MOVE_NEG_Z: return cad_menu_move (design, 2, -1.0f);
        case CAD_MENU_MOVE_POS_Z: return cad_menu_move (design, 2, 1.0f);

        case CAD_MENU_ADD_SPHERE:
            rc = cad_add_sphere (design, 0.5f, (vector3) {0, 0, 0});
            if (rc == cad_ok) { cad_select (design, design -> count - 1); }
            cad_menu_status (status, cap, "add sphere", rc);
            return rc;
        case CAD_MENU_ADD_CUBE:
            rc = cad_add_cube (design, (vector3) {0.5f, 0.5f, 0.5f},
                               (vector3) {0, 0, 0});
            if (rc == cad_ok) { cad_select (design, design -> count - 1); }
            cad_menu_status (status, cap, "add cube", rc);
            return rc;
        case CAD_MENU_ADD_CYLINDER:
            rc = cad_add_cylinder (design, 0.5f, 1.0f, (vector3) {0, 0, 0});
            if (rc == cad_ok) { cad_select (design, design -> count - 1); }
            cad_menu_status (status, cap, "add cylinder", rc);
            return rc;
        case CAD_MENU_MIRROR_X:
            rc = cad_mirror (design, 0);
            cad_menu_status (status, cap, "mirror X", rc);
            return rc;
        case CAD_MENU_ALIGN_MIN_X:
            rc = cad_align (design, 0, 0);
            cad_menu_status (status, cap, "align min X", rc);
            return rc;
        case CAD_MENU_ALIGN_MAX_X:
            rc = cad_align (design, 0, 2);
            cad_menu_status (status, cap, "align max X", rc);
            return rc;
        case CAD_MENU_ALIGN_CENTER_X:
            rc = cad_align (design, 0, 1);
            cad_menu_status (status, cap, "align center X", rc);
            return rc;
        case CAD_MENU_DISTRIBUTE_X:
            rc = cad_distribute (design, 0);
            cad_menu_status (status, cap, "distribute X", rc);
            return rc;

        case CAD_MENU_UNDO:
            rc = cad_undo_multi (design);
            cad_menu_settle_selection (design);
            cad_menu_status (status, cap, "undo", rc);
            return rc;
        case CAD_MENU_REDO:
            rc = cad_redo_multi (design);
            cad_menu_settle_selection (design);
            cad_menu_status (status, cap, "redo", rc);
            return rc;
        case CAD_MENU_GROUP:
            rc = cad_group_create (design, &gid);
            if (status && cap > 0) {
                if (rc == cad_ok) {
                    snprintf (status, cap, "group (id=%d)", gid);
                } else {
                    snprintf (status, cap, "group (rc=%d)", rc);
                }
            }
            return rc;
        case CAD_MENU_UNGROUP:
            rc = cad_ungroup (design);
            cad_menu_status (status, cap, "ungroup", rc);
            return rc;
        case CAD_MENU_COPY:
            rc = cad_copy (design);
            cad_menu_status (status, cap, "copy", rc);
            return rc;
        case CAD_MENU_PASTE:
            rc = cad_paste (design, (vector3) {0, 0, 0});
            cad_menu_settle_selection (design);
            cad_menu_status (status, cap, "paste at origin", rc);
            return rc;
        case CAD_MENU_MEASURE:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            other = (sel + 1 < design -> count) ? sel + 1 : sel - 1;
            if (other < 0) { return cad_bad_index; }
            if (status && cap > 0) {
                snprintf (status, cap, "distance(%d,%d) = %.3f m", sel, other,
                          cad_measure_distance (design, sel, other));
            }
            return cad_ok;
        case CAD_MENU_SET_DENSITY:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            rc = cad_set_mass (design, sel, mig_mass_mode_density,
                               CAD_DEFAULT_DENSITY);
            cad_menu_status (status, cap, "set default density", rc);
            return rc;
        case CAD_MENU_GROUP_JOIN_PREV:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            gid = -1;
            for (int i = sel - 1; i >= 0; i--) {
                if (design -> group_id [i] >= 0) {
                    gid = design -> group_id [i];
                    break;
                }
            }
            if (gid < 0) {
                if (status && cap > 0) {
                    snprintf (status, cap, "join group: no earlier group");
                }
                return cad_group_empty;
            }
            rc = cad_group_join (design, sel, gid);
            cad_menu_status (status, cap, "join previous group", rc);
            return rc;
        case CAD_MENU_SNAP_ALL:
            rc = cad_snap_all (design);
            cad_menu_status (status, cap, "snap all", rc);
            return rc;

        /* ---- Phase 2/3: selection UI, modes and analysis --------------- */
        case CAD_MENU_SEL_ALL:
            rc = cad_select_filter (design, CAD_SEL_FILTER_ALL);
            cad_menu_status (status, cap, "select all", rc);
            return rc;
        case CAD_MENU_SEL_FILTER_VISIBLE:
            rc = cad_select_filter (design, CAD_SEL_FILTER_VISIBLE);
            cad_menu_status (status, cap, "select visible", rc);
            return rc;
        case CAD_MENU_SEL_FILTER_UNLOCKED:
            rc = cad_select_filter (design, CAD_SEL_FILTER_UNLOCKED);
            cad_menu_status (status, cap, "select unlocked", rc);
            return rc;
        case CAD_MENU_SEL_FILTER_GROUP:
            rc = cad_select_filter (design, CAD_SEL_FILTER_GROUP);
            cad_menu_status (status, cap, "select group", rc);
            return rc;
        case CAD_MENU_SEL_FILTER_MATERIAL:
            rc = cad_select_filter (design, CAD_SEL_FILTER_MATERIAL);
            cad_menu_status (status, cap, "select material", rc);
            return rc;
        case CAD_MENU_SEL_FILTER_VOID:
            rc = cad_select_filter (design, CAD_SEL_FILTER_VOID);
            cad_menu_status (status, cap, "select void", rc);
            return rc;
        case CAD_MENU_TOGGLE_VISIBLE:
        case CAD_MENU_TOGGLE_LOCKED: {
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            int flag = 0;
            rc = (action == CAD_MENU_TOGGLE_VISIBLE)
                ? cad_get_visible (design, sel, &flag)
                : cad_get_locked (design, sel, &flag);
            if (rc != cad_ok) { return rc; }
            flag = flag ? 0 : 1;
            rc = (action == CAD_MENU_TOGGLE_VISIBLE)
                ? cad_set_visible (design, sel, flag)
                : cad_set_locked (design, sel, flag);
            cad_menu_status (status, cap,
                (action == CAD_MENU_TOGGLE_VISIBLE)
                    ? (flag ? "show part" : "hide part")
                    : (flag ? "lock part" : "unlock part"), rc);
            return rc;
        }
        case CAD_MENU_ORTHO_TOGGLE: {
            int mode = 0;
            rc = cad_get_ortho (design, &mode);
            if (rc != cad_ok) { return rc; }
            rc = cad_set_ortho (design, !mode);
            cad_menu_status (status, cap, mode ? "perspective view" :
                             "orthographic view", rc);
            return rc;
        }
        case CAD_MENU_VIEW_ISO:
        case CAD_MENU_VIEW_FRONT:
        case CAD_MENU_VIEW_BACK:
        case CAD_MENU_VIEW_LEFT:
        case CAD_MENU_VIEW_RIGHT:
        case CAD_MENU_VIEW_TOP:
        case CAD_MENU_VIEW_BOTTOM: {
            const int preset = (action == CAD_MENU_VIEW_ISO) ? CAD_VIEW_ISO
                : (action == CAD_MENU_VIEW_FRONT) ? CAD_VIEW_FRONT
                : (action == CAD_MENU_VIEW_BACK) ? CAD_VIEW_BACK
                : (action == CAD_MENU_VIEW_LEFT) ? CAD_VIEW_LEFT
                : (action == CAD_MENU_VIEW_RIGHT) ? CAD_VIEW_RIGHT
                : (action == CAD_MENU_VIEW_TOP) ? CAD_VIEW_TOP : CAD_VIEW_BOTTOM;
            rc = cad_set_view_preset (design, preset);
            cad_menu_status (status, cap, "standard view", rc);
            return rc;
        }
        case CAD_MENU_SCALE_UP:
        case CAD_MENU_SCALE_DOWN:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            rc = cad_scale (design, sel,
                (action == CAD_MENU_SCALE_UP) ? 2.0f : 0.5f);
            cad_menu_status (status, cap,
                (action == CAD_MENU_SCALE_UP) ? "scale x2" : "scale /2", rc);
            return rc;
        case CAD_MENU_ROTATE_X:
        case CAD_MENU_ROTATE_Y:
        case CAD_MENU_ROTATE_Z:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            rc = cad_rotate_degrees (design, sel,
                (action == CAD_MENU_ROTATE_X) ? 0
                : (action == CAD_MENU_ROTATE_Y) ? 1 : 2, 90.0f);
            cad_menu_status (status, cap, "rotate +90", rc);
            return rc;
        case CAD_MENU_MEASURE_BOUNDS: {
            vector3 lo, hi;
            rc = cad_measure_bounds (design, &lo, &hi);
            if (status && cap > 0) {
                snprintf (status, cap,
                    "bounds (%.3g,%.3g,%.3g)..(%.3g,%.3g,%.3g) rc=%d",
                    (double) lo.x, (double) lo.y, (double) lo.z,
                    (double) hi.x, (double) hi.y, (double) hi.z, rc);
            }
            return rc;
        }
        case CAD_MENU_MEASURE_MASS: {
            double mass = 0.0;
            rc = cad_measure_mass (design, &mass);
            if (status && cap > 0) {
                snprintf (status, cap, "mass %.6g kg rc=%d", mass, rc);
            }
            return rc;
        }
        case CAD_MENU_MEASURE_VOLUME: {
            double volume = 0.0;
            rc = cad_measure_volume (design, &volume);
            if (status && cap > 0) {
                snprintf (status, cap, "signed volume %.6g m^3 rc=%d",
                          volume, rc);
            }
            return rc;
        }
        case CAD_MENU_MEASURE_GAP:
            sel = cad_menu_settle_selection (design);
            if (sel < 0) { return cad_bad_index; }
            if (design -> count < 2) {
                if (status && cap > 0) {
                    snprintf (status, cap, "gap: need two parts");
                }
                return cad_bad_index;
            }
            other = (sel + 1 < design -> count) ? sel + 1 : sel - 1;
            float gap = 0.0f;
            rc = cad_measure_gap (design, sel, other, 0, &gap);
            if (status && cap > 0) {
                snprintf (status, cap, "X gap(%d,%d) %.3g m rc=%d",
                          sel, other, (double) gap, rc);
            }
            return rc;
        default:
            return cad_bad_arg;
    }
}

void cad_menu_describe (int page, char *buf, size_t cap) {
    if (!buf || cap == 0) { return; }
    if (page == CAD_MENU_PAGE_SELECTION) {
        snprintf (buf, cap,
            "CAD 7 Selection | [1] next [2] prev [3] clear [4] del [5] dup "
            "[6] @0 [G/H]X [J/K]Y [U/I]Z [A]all [V/N/M/O/B] filter "
            "[T]vis [L]lock | [8] add [9] group [0] close");
    } else if (page == CAD_MENU_PAGE_ADD) {
        snprintf (buf, cap,
            "CAD 8 Add/transform | [1] sphere [2] cube [3] cylinder "
            "[4] mirrorX [5] minX [6] maxX [Q] centerX [W] distribX "
            "[E/R/T] rotXYZ [Y/U] scale | [7] select [9] group [0] close");
    } else if (page == CAD_MENU_PAGE_GROUP) {
        snprintf (buf, cap,
            "CAD 9 Group/analyze | [1] undo [2] redo [3] group [4] ungroup "
            "[5] copy [6] paste [Q] dist [W] density [E] join [R] snap "
            "[A]bounds [S]mass [D]vol [F]gap [I/J/K/L]view [O]ortho | "
            "[7] select [8] add [0] close");
    } else {
        snprintf (buf, cap, "CAD menus closed");
    }
}

/* ---- Phase 3: parameterized authoring tools -------------------------
 * The GUI sends numbers; the semantic verb and its status stay here. No
 * fallback to the active part: an explicit target means exactly that slot,
 * so a stale panel index can never silently cut the wrong cube. */
int cad_menu_tool_subtract_box (cad_design *design, int target,
                                vector3 center, vector3 half_extensions,
                                char *status, size_t cap) {
    if (status && cap > 0) { status [0] = '\0'; }
    if (!design) { return cad_null; }
    const int rc = cad_subtract_box (design, target, center, half_extensions);
    if (status && cap > 0) {
        snprintf (status, cap,
            "subtract box @%d c(%.3g,%.3g,%.3g) h(%.3g,%.3g,%.3g) rc=%d",
            target, (double) center.x, (double) center.y, (double) center.z,
            (double) half_extensions.x, (double) half_extensions.y,
            (double) half_extensions.z, rc);
    }
    return rc;
}

int cad_menu_tool_subtract_sphere (cad_design *design, int target,
                                   vector3 center, float radius,
                                   char *status, size_t cap) {
    if (status && cap > 0) { status [0] = '\0'; }
    if (!design) { return cad_null; }
    const int rc = cad_subtract_sphere (design, target, center, radius);
    if (status && cap > 0) {
        snprintf (status, cap,
            "subtract sphere @%d c(%.3g,%.3g,%.3g) r=%.3g rc=%d",
            target, (double) center.x, (double) center.y, (double) center.z,
            (double) radius, rc);
    }
    return rc;
}

/* Pure derived report: every value comes from the existing measure verbs,
 * so the panel cannot drift from the headless analysis truth. Parts 0/1 are
 * the deterministic gap/distance pair (the explicit two-click picker is a
 * later slice); an empty/one-part design reports n/a instead of inventing
 * a neighbour. */
int cad_menu_analysis_report (const cad_design *design, char *buf, size_t cap) {
    if (buf && cap > 0) { buf [0] = '\0'; }
    if (!design || !buf) { return cad_null; }
    if (cap < CAD_MENU_REPORT_MIN_CAP) { return cad_bad_arg; }

    vector3 lo, hi;
    int rc = cad_measure_bounds (design, &lo, &hi);
    if (rc != cad_ok) { return rc; }
    double mass = 0.0, volume = 0.0;
    rc = cad_measure_mass (design, &mass);
    if (rc != cad_ok) { return rc; }
    rc = cad_measure_volume (design, &volume);
    if (rc != cad_ok) { return rc; }

    const vector3 center = {0.5f * (lo.x + hi.x), 0.5f * (lo.y + hi.y),
                            0.5f * (lo.z + hi.z)};
    const vector3 extents = {hi.x - lo.x, hi.y - lo.y, hi.z - lo.z};
    if (design -> count >= 2) {
        float gap = 0.0f;
        rc = cad_measure_gap (design, 0, 1, 0, &gap);
        if (rc != cad_ok) { return rc; }
        const float distance = cad_measure_distance (design, 0, 1);
        snprintf (buf, cap,
            "analysis | parts %d | bounds center (%.6g,%.6g,%.6g) "
            "extents (%.6g,%.6g,%.6g) | mass %.6g kg | "
            "signed volume %.6g m^3 | X gap(0,1) %.6g m | "
            "distance(0,1) %.6g m",
            design -> count, (double) center.x, (double) center.y,
            (double) center.z, (double) extents.x, (double) extents.y,
            (double) extents.z, mass, volume, (double) gap,
            (double) distance);
    } else {
        snprintf (buf, cap,
            "analysis | parts %d | bounds center (%.6g,%.6g,%.6g) "
            "extents (%.6g,%.6g,%.6g) | mass %.6g kg | "
            "signed volume %.6g m^3 | X gap n/a | distance n/a",
            design -> count, (double) center.x, (double) center.y,
            (double) center.z, (double) extents.x, (double) extents.y,
            (double) extents.z, mass, volume);
    }
    return cad_ok;
}
