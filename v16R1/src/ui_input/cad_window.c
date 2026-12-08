/* MIG WP4 4.6c: the miniature CAD WINDOW. See cad_window.h.
 *
 * A real graphics window you sit inside and edit with — a GtkGLArea
 * viewport with its OWN self-contained GL setup (own inline-shader
 * program, own VAOs/VBOs built from unit meshes compiled in this TU,
 * own matrices): it never touches the main renderer's globals, shaders
 * or meshes, exactly like the 4.4 panel never touched the scene. The
 * window recipe is cloned from ui_input/mig_editor.c (plain GtkWindow,
 * transient for the main window, CSS keyed on the widget name, Esc
 * closes, destroy handler nulls the globals, never modal) and the GL
 * recipe from root_gtk.c (has_depth_buffer, allowed GL, realize ->
 * make_current + init, render -> viewport + draw).
 *
 * Nothing here calls the main renderer or the physics world; the
 * window drives the LANDED headless truth and the GATED view math:
 *   - cad_design + the whole verb set (cad/cad_editor.c) — the model;
 *   - cad_view_camera / ray-from-screen / pick_* / ray_plane
 *     (cad/cad_view_math.c) — the clicking and dragging.
 *
 * Interaction (WP4 4.6m — THE FROM-SCRATCH CONTROL PURGE; the user's
 * ruling: "wasd and mouse to move around, just like the real engine
 * itself. right click to place a object, left click ON a object to
 * move it around, middle click to destroy the object, when the object
 * is being clicked, ikl keys determine precise movements (just like
 * the mosue can move the objects around, ijkl moves objects around
 * much more precisely.). arrow keys resize statically the object
 * being selected (left and right for x axis, up arrow for y axis,
 * down arrow for z axis changes). remove ALL OTHER KEYBINDS for now
 * we are making this from scratch"). The window runs EXACTLY this
 * scheme over the 4.6j engine core — the lock/steer/fly/crosshair/
 * carry/drop-rule machinery and the S4b/typing-block/focus rulings
 * are untouched:
 *   - FLY + FREE LOOK (WP4 4.6n — the user's fix ruling: "make it so
 *     that the camera with the mouse pivot is free JUST like the
 *     original engine itself"): pointer-locked mouse-look at
 *     steer_sensitivity (Wayland drains the relative deltas once per
 *     tick; X11 steers per motion event with the re-centre warp), WASD
 *     + Space/Shift at move_speed x0.2 (the engine's debug-fly), the
 *     scroll wheel dollies the eye along the view (a camera control,
 *     not a keybind). The camera is FIRST-PERSON: a look rotates the
 *     view about the EYE — cw_rotate_view captures the eye BEFORE the
 *     yaw/pitch change and recomputes the orbit bookkeeping (target =
 *     eye + forward*distance) AFTER — instead of 4.6j's orbit swing,
 *     which pivoted the eye around a target point pinned on the grid
 *     (the reported "view is LOCKED to the grid itself"). UNLOCKED
 *     plain LMB stays the engine's re-engage (the S4b rule): the
 *     click ACQUIRES the lock and nothing else.
 *   - LMB (locked): grab the part under the crosshair (the
 *     drag_weld_press port: pick selects, miss clears, grab at the
 *     hit depth, the part rides the ray every frame with the floor
 *     clamp); release runs the 4.6i DROP RULE (covering bounds
 *     touch/overlap = the pose JOINS the composite; free space =
 *     straight-down gravity settle to the highest supporter or the
 *     floor, landed EXACTLY). An Esc mid-carry unlocks and the carry
 *     follows the cursor until the release.
 *   - IJKL (WP4 4.6p — the user's ruling: "make ijkl like the arrows
 *     keys (ikl toggles x y z motion, j toggles increase or
 *     decrease)" — supersedes BOTH earlier meanings; IJKL never
 *     moves the camera): I/K/L = x/y/z MOTION, J toggles the +/-
 *     direction (the arrows' Left), one CW_NUDGE_STEP (0.05 m — the
 *     resize pitch) per press in the toggled direction, shown as
 *     "mov +/-" in the status. Presses are event-driven like the
 *     arrows (key repeat fires repeated steps), NOT lock-gated,
 *     frozen during the settle fall (the arrows' own guard). WHILE
 *     CARRYING the axis step folds into the grip offset
 *     (cw_drag_offset — a world-space vector), so it survives the
 *     every-frame ray recompute and the floor clamp still wins.
 *     WHILE FREE it moves the SELECTED part: the step writes EXACT
 *     (cw_write_exact — snap bypassed, a direct move is a surface
 *     truth) and the floor wins after (the resize lift rule).
 *     Silent with nothing selected and not carrying.
 *   - RMB: PLACE the picker shape at the aim point — the crosshair
 *     while locked, the cursor ray while unlocked; no-op while a
 *     carry is live (the carried part sits at the crosshair; a place
 *     there would double-book the spot). ON a part surface the new
 *     part's center is the hit point PLUS the outward normal scaled
 *     by the new part's extent along that normal — it TOUCHES the
 *     surface exactly (the magnet's exact-touch rule, so the
 *     weld-on-drop release rule holds); on empty space it rests on
 *     the floor under the ray (the y = 0 plane), or floats
 *     CW_PLACE_REACH (3 m) out when the ray never meets the floor.
 *     1/2/3 PICK the shape RMB places (sphere/cube/cylinder at the
 *     standing 0.25 m dims; default cube) — the user's "keep 1/2/3 as
 *     pickers" ruling; they no longer add parts directly.
 *   - MMB: DESTROY — under the crosshair while locked (the user's
 *     "middle click to destroy the object"), the selection while
 *     unlocked. cad_delete re-indexes the design, so the carry and
 *     settle slots are retargeted or cancelled BEFORE the delete
 *     (the keyboard verbs' mid-motion guard, now applied to the mouse
 *     verb — the 4.6j MMB-mid-carry hazard closed).
 *   - ARROWS (the user's axis ruling: "right, up, down is x, y, z
 *     axis, and the left arrow is a toggle for is it increasing or is
 *     it decreasing"): Right/Up/Down step the SELECTED part's X/Y/Z
 *     dimension by CW_RESIZE_STEP (0.05 m; GTK key repeat keeps a
 *     held arrow stepping) in the current direction; LEFT toggles
 *     that direction (+/-, shown in the status). A sphere's arrows
 *     all drive its one radius; a cube's arrow drives the matching
 *     half extension; a cylinder's X arrow drives its half length
 *     (the axle is LOCAL X) and Y/Z drive the radius. Resize never
 *     shifts indices, so arrows work MID-CARRY (the carried part's
 *     floor clamp refreshes with the new extent); they freeze during
 *     the settle fall. The floor wins after every resize (the lift is
 *     written exact).
 *   - G (the user's snap ruling: "free placement, BUT with a keybind
 *     when a object is selected to place it in the nearest snap"): a
 *     ONE-SHOT that snaps the SELECTED part to the nearest
 *     CW_SNAP_STEP (0.25 m) grid multiple, the floor winning (the
 *     lift is written exact). New designs start FREE (snap 0): with
 *     the G toggle purged, the 4.6h snapped default would quantize
 *     every move and nudge — this supersedes that default.
 *   - REMOVED with the purge: 1/2/3 direct adds, the Delete key, D
 *     duplicate, A array, X/Y/Z rotate, G-as-toggle, R rot-snap, M
 *     magnet (the magnet machinery went with its keybind; the
 *     weld-on-drop release rule keeps its covering-sphere math), F
 *     floor-drop, S/L save/load keys, P spawn key, and the unlocked
 *     Shift+LMB pan/plane-drag modes (Shift is fly-down only).
 *     Save/Load/Spawn remain as BUTTONS; the two-stage Esc, the
 *     typing block and the focus-leave unlock are unchanged.
 *   - The lock releases when the window loses keyboard focus (the
 *     engine's on_focus_out pattern) and on destroy. Typing-block
 *     ruling (WP4 4.6g) unchanged: while the name entry holds focus
 *     the CAD keys AND the fly latches are dead (typing must not
 *     spawn parts or fly the camera), only Esc works; the window
 *     opens viewport-focused and a click into the viewport returns
 *     the keys.
 *
 * Persistence is the frozen spec grammar staged through the shared
 * mig_spec_store (the terminal, microvim and the 4.4 panel all read
 * the same store): save = cad_design_to_spec -> canonical emit ->
 * temp file -> full parse round trip -> store add (write-on-success);
 * load = the selected store spec -> cad_design_from_spec.
 *
 * Connection ruling history (the user's calls): WP4 4.6c shipped this
 * window as DEAD CODE (no keybind, nothing called it). WP4 4.6d lifted
 * that: key 2 in the FREE state toggles the window through
 * simulation_input_dispatch (the resize-panel T pattern). WP4 4.6e
 * completed the connect: P / the Spawn button validate through
 * cad_build (the gated seam) and hand the RAW assembly-frame parts to
 * physics_world_add_composite — the body spawns at the design's COM,
 * i.e. exactly as drawn, because the CAD frame IS the world frame.
 * This is the ONLY TU of the 4.6 family that touches the physics
 * world; the editor model cannot mutate a world BY DESIGN, which is
 * what keeps it gateable (mpe_engine.h already carries
 * core/physics_world.h transitively — no new include).
 *
 * Input isolation (WP4 4.6f, the user's ruling): while the user is
 * inside this window, the MAIN engine window must not react to any
 * input. The mechanism: opening (or focusing) this window releases the
 * main window's pointer lock (the relative-pointer grab is GLOBAL —
 * while live, mouse motion over THIS window fed the main camera) and
 * the main window's focus-out clears every input latch; keys route to
 * whichever toplevel has focus, so the main engine sees none. The lock
 * re-engages on the next deliberate main-window click — main becomes
 * active again only when the user deliberately returns to it.
 *
 * Determinism: this is authoring-path math (a human holds the mouse);
 * sinf/cosf here are the documented cold-path ruling, the per-tick
 * solver ban is untouched. MATH_PI (math3d.h), never M_PI.
 */
#include "cad_window.h"
#include "cad_menus.h" /* closing the window closes its menu pages */
#include "../mpe_engine.h"
#include "../cad/cad_editor.h"
#include "../cad/cad_view_math.h"
#include "../core/event_log.h"
#include "term_priv.h"
#include "mig_editor.h" /* WP4 4.6p: the save notifies the 4.4 panel */
#include "mouse_lock.h"
#include <gtk/gtk.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* The public panel hooks are called by the thin menu wrapper; the static
 * implementations live with the GTK widgets below. */
static void cw_refresh_panels (void);
static mig_part_type cw_geom_twin (mig_part_type t);


/* ---- widget handles --------------------------------------------------- */

static GtkWidget *cw_window = NULL;
static GtkWidget *cw_gl_area = NULL;
static GtkWidget *cw_name_entry = NULL;
static GtkWidget *cw_spec_dropdown = NULL;
static GtkWidget *cw_status_label = NULL;
static GtkWidget *cw_tree = NULL;
static GtkWidget *cw_prop_title = NULL;
static GtkWidget *cw_prop_detail = NULL;
static GtkWidget *cw_prop_pos [3] = {NULL, NULL, NULL};
static GtkWidget *cw_prop_dims = NULL;
static GtkWidget *cw_prop_mass = NULL;
static GtkWidget *cw_prop_name = NULL;
static GtkWidget *cw_prop_color = NULL;
static GtkWidget *cw_prop_visible = NULL;
static GtkWidget *cw_prop_locked = NULL;
static GtkWidget *cw_tool_target = NULL;
static GtkWidget *cw_tool_center [3] = {NULL, NULL, NULL};
static GtkWidget *cw_tool_half [3] = {NULL, NULL, NULL};
static GtkWidget *cw_tool_radius = NULL;
static GtkWidget *cw_analysis_label = NULL;
static GtkWidget *cw_grid_check = NULL;
static int cw_tree_syncing = 0;
static int cw_prop_syncing = 0;
static int cw_show_grid = 1;
static guint cw_timeout_id = 0;

/* ---- the model + camera (window-owned statics; the design survives
 * close/reopen so a toggle never loses work) ---- */

static cad_design cw_design;
static cad_view_camera cw_camera;
static int cw_design_ready = 0;

/* Interaction modes: one motion at a time. WP4 4.6h split the old
 * CW_MODE_DRAG into CW_MODE_CARRY (the ENGINE grab — the drag_weld
 * precedent: grab at the hit point, the part rides the ray at the
 * grabbed depth, full 3D); WP4 4.6i added CW_MODE_SETTLING: the
 * post-release gravity drop (the engine's dropped-body rule — see
 * cw_release_carry). WP4 4.6j REMOVED CW_MODE_ORBIT: unlocked LMB now
 * ACQUIRES the pointer lock (the engine's re-engage rule) instead of
 * orbiting; looking around is the locked mouse-look. WP4 4.6m removed
 * CW_MODE_PAN / CW_MODE_PLANE_DRAG with the unlocked Shift+LMB
 * fallback (Shift is fly-down only now). */
enum {
    CW_MODE_IDLE = 0,
    CW_MODE_CARRY,      /* LMB: engine-style ray carry (crosshair while locked) */
    CW_MODE_SETTLING    /* post-release gravity drop to rest */
};
static int cw_mode = CW_MODE_IDLE;
static double cw_last_x = 0.0;
static double cw_last_y = 0.0;
static int cw_drag_part = -1;     /* index while CARRY */
static vector3 cw_drag_offset = {0.0f, 0.0f, 0.0f}; /* part - grab point */
/* WP4 4.6h carry + placement state (window-local, like the camera —
 * the design struct stays pure model data). cw_drag_t = the grabbed
 * depth along the pick ray (drag_weld's grab-distance semantics);
 * cw_drag_floor_y = the part's oriented down-extent at grab time (the
 * carry never dips it under the floor). */
static float cw_drag_t = 0.0f;
static float cw_drag_floor_y = 0.0f;
/* WP4 4.6p, the user's ruling "make ijkl like the arrows keys": IJKL
 * is per-press axis motion (I/K/L = x/y/z, J = the +/- toggle), so
 * the nudge rides the ARROWS' event-driven discipline — no IJKL
 * latches exist (the fly latches remain). cw_nudge_dir is that
 * toggle (+1 increase, -1 decrease, shown as "mov +/-"). cw_place_type
 * is the shape RMB places (1/2/3 pick solid; 4/5/6 pick void sphere /
 * cube / cylinder; default cube); key 8 cycles the same place-type menu
 * the main engine's spawn gun uses, key 9 toggles solid vs void
 * placement (WP7 7.0b: a void is a subtractive record, density-only,
 * drawn dimmer so a cavity reads as absence);
 * cw_resize_grow is the arrow-key resize DIRECTION the Left arrow
 * toggles (+1 grow, -1 shrink; the user's axis ruling: right/up/down
 * = x/y/z, left = the toggle). */
static int cw_nudge_dir = 1;
static int cw_place_type = mig_part_cube; /* 0 sphere, 1 cube, 2 cylinder */
static int cw_place_void = 0;             /* 0 solid, 1 void (key 9) */
static int cw_resize_grow = 1;
/* WP4 4.6i: the tick-driven carry recomputes the target EVERY frame
 * (the drag_weld_tick analog — the engine's carry also runs from the
 * frame dispatch, not from motion events), so it needs the last
 * cursor position: zoom mid-carry keeps the part glued. */
static double cw_cursor_x = 0.0;
static double cw_cursor_y = 0.0;
/* WP4 4.6i: the SETTLE — a part released in free space falls straight
 * down (the engine zeroes the carried body's velocity every frame, so
 * its release is a pure vertical fall) and lands at rest on the floor
 * or the highest supporter below. One slot; a new press snaps a
 * falling part to its rest instantly. */
static int cw_settle_part = -1;
static float cw_settle_y = 0.0f;
static float cw_settle_v = 0.0f;
static float cw_settle_rest_y = 0.0f;
/* WP4 4.6j: the ENGINE'S pointer lock, held by THIS window.
 * cw_look_locked is window-local (main_inputs.is_mouse_locked stays
 * FALSE — that flag is the engine's own lock state and setting it
 * would feed CAD deltas to the main camera; the engine's poll never
 * sees this lock). The cw_key_* flags are the FLY latches (the
 * engine's on_keypress/on_key_released pattern: press sets, release
 * clears — polled by the tick, so key repeat never matters). */
static int cw_look_locked = 0;
/* Phase 2 CAD mouse navigation: Alt+drag orbits about the MODEL (the
 * gated cad_view_orbit helper); MMB drag pans; a clean MMB click keeps
 * the old destroy verb. Neither touch is a design edit. */
static int cw_orbiting = 0;
static int cw_panning = 0;
static double cw_nav_start_x = 0.0;
static double cw_nav_start_y = 0.0;
static double cw_nav_last_x = 0.0;
static double cw_nav_last_y = 0.0;
static int cw_nav_moved = 0;
static int cw_key_w = 0;
static int cw_key_a = 0;
static int cw_key_s = 0;
static int cw_key_d = 0;
static int cw_key_up = 0;    /* Space */
static int cw_key_down = 0;  /* Shift */

/* ---- GL state (this window's own context; rebuilt per open) ---- */

static GLuint cw_program = 0;
static GLint cw_u_viewproj = -1;
static GLint cw_u_model = -1;
static GLint cw_u_inv_scale = -1;
static GLint cw_u_color = -1;
static GLint cw_u_selected = -1;
static GLint cw_u_unlit = -1;
static GLuint cw_vao_sphere = 0;
static GLuint cw_vbo_sphere = 0;
static int cw_count_sphere = 0;
static GLuint cw_vao_cube = 0;
static GLuint cw_vbo_cube = 0;
static int cw_count_cube = 0;
static GLuint cw_vao_cylinder = 0;
static GLuint cw_vbo_cylinder = 0;
static int cw_count_cylinder = 0;
static GLuint cw_vao_grid = 0;
static GLuint cw_vbo_grid = 0;
static int cw_count_grid = 0;
static GLuint cw_vao_crosshair = 0;
static GLuint cw_vbo_crosshair = 0;
static int cw_count_crosshair = 0;
static GLuint cw_vao_axes = 0;
static GLuint cw_vbo_axes = 0;
static int cw_count_axes = 0;

/* Vertex format: {pos3, normal3} interleaved (6 floats). The unit
 * meshes are built once per open into these static buffers:
 *   sphere: 12 rings x 16 sectors x 2 tris x 3 verts x 6 floats
 *   cube:   6 faces x 2 tris x 3 verts x 6 floats
 *   cyl:    24 segs x (2 side + 2 caps) tris x 3 verts x 6 floats
 *   grid:   21 lines x 2 axes x 2 verts x 6 floats
 *   cross:  2 lines x 2 verts x 6 floats (NDC, 4.6j)
 *   axes:   3 lines x 2 verts x 6 floats (world origin markers) */
#define CW_SPHERE_FLOATS (12 * 16 * 2 * 3 * 6)
#define CW_CUBE_FLOATS (6 * 2 * 3 * 6)
#define CW_CYLINDER_FLOATS (24 * 4 * 3 * 6)
#define CW_GRID_FLOATS (21 * 2 * 2 * 6)
#define CW_CROSSHAIR_FLOATS (2 * 2 * 6)
#define CW_AXES_FLOATS (3 * 2 * 6)
static float cw_mesh_sphere [CW_SPHERE_FLOATS];
static float cw_mesh_cube [CW_CUBE_FLOATS];
static float cw_mesh_cylinder [CW_CYLINDER_FLOATS];
static float cw_mesh_grid [CW_GRID_FLOATS];
static float cw_mesh_crosshair [CW_CROSSHAIR_FLOATS];
static float cw_mesh_axes [CW_AXES_FLOATS];

/* ---- shaders (inline string literals: no file dependencies, the
 * window's own program — the main renderer's shader files are
 * untouched) ---- */

static const char *CW_VERT_SRC =
    "#version 330 core\n"
    "layout (location = 0) in vec3 a_pos;\n"
    "layout (location = 1) in vec3 a_normal;\n"
    "uniform mat4 u_viewproj;\n"
    "uniform mat4 u_model;\n"
    "uniform vec3 u_inv_scale;\n"
    "out vec3 v_normal;\n"
    "void main () {\n"
    "    gl_Position = u_viewproj * u_model * vec4 (a_pos, 1.0);\n"
    "    /* exact axis-aligned-scale normal fixup: world normal =\n"
    "     * R * diag(1/s) * n (normalized in the fragment stage) */\n"
    "    v_normal = mat3 (u_model) * (u_inv_scale * a_normal);\n"
    "}\n";

static const char *CW_FRAG_SRC =
    "#version 330 core\n"
    "in vec3 v_normal;\n"
    "uniform vec3 u_color;\n"
    "uniform float u_selected;\n"
    "uniform float u_unlit;\n"
    "out vec4 frag;\n"
    "void main () {\n"
    "    vec3 n = normalize (v_normal);\n"
    "    vec3 light = normalize (vec3 (0.4, 0.85, 0.35));\n"
    "    float diff = dot (n, light) * 0.55 + 0.45;\n"
    "    vec3 col = u_color * diff;\n"
    "    if (u_selected > 0.5) { col = mix (col, vec3 (1.0, 0.85, 0.25), 0.4); }\n"
    "    if (u_unlit > 0.5) { col = u_color; }\n"
    "    frag = vec4 (col, 1.0);\n"
    "}\n";

/* ---- mesh fill helpers ------------------------------------------------ */

static int cw_vert (float *out, int n, const float p [3], const float nrm [3]) {
    out [n] = p [0]; out [n + 1] = p [1]; out [n + 2] = p [2];
    out [n + 3] = nrm [0]; out [n + 4] = nrm [1]; out [n + 5] = nrm [2];
    return n + 6;
}

static int cw_tri (float *out, int n, const float a [3], const float b [3],
                   const float c [3], const float na [3], const float nb [3],
                   const float nc [3]) {
    n = cw_vert (out, n, a, na);
    n = cw_vert (out, n, b, nb);
    return cw_vert (out, n, c, nc);
}

/* Unit sphere, radius 1 about the origin (normals = positions). */
static int cw_fill_sphere (float *out) {
    const int lat_rings = 12;
    const int lon_sectors = 16;
    int n = 0;
    for (int i = 0; i < lat_rings; i++) {
        for (int j = 0; j < lon_sectors; j++) {
            const float p0 = ((float) i / (float) lat_rings) * (float) MATH_PI -
                             (float) MATH_PI * 0.5f;
            const float p1 = ((float) (i + 1) / (float) lat_rings) * (float) MATH_PI -
                             (float) MATH_PI * 0.5f;
            const float t0 = ((float) j / (float) lon_sectors) * (float) MATH_PI * 2.0f;
            const float t1 = ((float) (j + 1) / (float) lon_sectors) * (float) MATH_PI * 2.0f;
            const float v00 [3] = {cosf (p0) * sinf (t0), sinf (p0), cosf (p0) * cosf (t0)};
            const float v01 [3] = {cosf (p0) * sinf (t1), sinf (p0), cosf (p0) * cosf (t1)};
            const float v10 [3] = {cosf (p1) * sinf (t0), sinf (p1), cosf (p1) * cosf (t0)};
            const float v11 [3] = {cosf (p1) * sinf (t1), sinf (p1), cosf (p1) * cosf (t1)};
            n = cw_tri (out, n, v00, v10, v11, v00, v10, v11);
            n = cw_tri (out, n, v00, v11, v01, v00, v11, v01);
        }
    }
    return n / 6;
}

/* Unit cube, half-extents 1 (verts at +-1), flat face normals. */
static int cw_fill_cube (float *out) {
    static const float faces [6] [4] [3] = {
        {{1.0f, -1.0f, -1.0f}, {1.0f, 1.0f, -1.0f}, {1.0f, 1.0f, 1.0f}, {1.0f, -1.0f, 1.0f}},
        {{-1.0f, -1.0f, 1.0f}, {-1.0f, 1.0f, 1.0f}, {-1.0f, 1.0f, -1.0f}, {-1.0f, -1.0f, -1.0f}},
        {{-1.0f, 1.0f, -1.0f}, {-1.0f, 1.0f, 1.0f}, {1.0f, 1.0f, 1.0f}, {1.0f, 1.0f, -1.0f}},
        {{-1.0f, -1.0f, 1.0f}, {-1.0f, -1.0f, -1.0f}, {1.0f, -1.0f, -1.0f}, {1.0f, -1.0f, 1.0f}},
        {{-1.0f, -1.0f, 1.0f}, {1.0f, -1.0f, 1.0f}, {1.0f, 1.0f, 1.0f}, {-1.0f, 1.0f, 1.0f}},
        {{1.0f, -1.0f, -1.0f}, {-1.0f, -1.0f, -1.0f}, {-1.0f, 1.0f, -1.0f}, {1.0f, 1.0f, -1.0f}}
    };
    static const float normals [6] [3] = {
        {1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
        {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -1.0f}
    };
    int n = 0;
    for (int f = 0; f < 6; f++) {
        n = cw_tri (out, n, faces [f] [0], faces [f] [1], faces [f] [2],
                    normals [f], normals [f], normals [f]);
        n = cw_tri (out, n, faces [f] [0], faces [f] [2], faces [f] [3],
                    normals [f], normals [f], normals [f]);
    }
    return n / 6;
}

/* Unit cylinder: radius 1 in the Y/Z plane, half length 1 along X —
 * the axle is LOCAL X (MPE_FTC_090). Smooth sides, fanned end caps. */
static int cw_fill_cylinder (float *out) {
    const int segs = 24;
    int n = 0;
    for (int j = 0; j < segs; j++) {
        const float a0 = ((float) j / (float) segs) * (float) MATH_PI * 2.0f;
        const float a1 = ((float) (j + 1) / (float) segs) * (float) MATH_PI * 2.0f;
        const float c0 [2] = {cosf (a0), sinf (a0)}; /* (y, z) on the ring */
        const float c1 [2] = {cosf (a1), sinf (a1)};
        const float n00 [3] = {0.0f, c0 [0], c0 [1]};
        const float n01 [3] = {0.0f, c0 [0], c0 [1]};
        const float n10 [3] = {0.0f, c1 [0], c1 [1]};
        const float n11 [3] = {0.0f, c1 [0], c1 [1]};
        const float p00 [3] = {-1.0f, c0 [0], c0 [1]};
        const float p01 [3] = {1.0f, c0 [0], c0 [1]};
        const float p10 [3] = {-1.0f, c1 [0], c1 [1]};
        const float p11 [3] = {1.0f, c1 [0], c1 [1]};
        n = cw_tri (out, n, p00, p10, p11, n00, n10, n11);
        n = cw_tri (out, n, p00, p11, p01, n00, n11, n01);
    }
    for (int cap = 0; cap < 2; cap++) {
        const float x = (cap == 0) ? 1.0f : -1.0f;
        const float cn [3] = {x, 0.0f, 0.0f};
        const float center [3] = {x, 0.0f, 0.0f};
        for (int j = 0; j < segs; j++) {
            const float a0 = ((float) j / (float) segs) * (float) MATH_PI * 2.0f;
            const float a1 = ((float) (j + 1) / (float) segs) * (float) MATH_PI * 2.0f;
            const float r0 [3] = {x, cosf (a0), sinf (a0)};
            const float r1 [3] = {x, cosf (a1), sinf (a1)};
            n = cw_tri (out, n, center, r0, r1, cn, cn, cn);
        }
    }
    return n / 6;
}

/* The floor grid the window drags on: y = 0 lines, x and z from
 * -10..10 step 1 (normals unused — drawn unlit). */
static int cw_fill_grid (float *out) {
    const float nrm [3] = {0.0f, 1.0f, 0.0f};
    int n = 0;
    for (int k = -10; k <= 10; k++) {
        const float f = (float) k;
        const float a [3] = {f, 0.0f, -10.0f};
        const float b [3] = {f, 0.0f, 10.0f};
        const float c [3] = {-10.0f, 0.0f, f};
        const float d [3] = {10.0f, 0.0f, f};
        n = cw_vert (out, n, a, nrm);
        n = cw_vert (out, n, b, nrm);
        n = cw_vert (out, n, c, nrm);
        n = cw_vert (out, n, d, nrm);
    }
    return n / 6;
}

/* The crosshair shown while the pointer is LOCKED (4.6j): two short
 * NDC lines through (0, 0) — with identity u_viewproj + u_model the
 * positions pass straight through as clip coords, so the crosshair is
 * always exactly at the screen center no matter the camera. Normals
 * unused (drawn unlit). WP4 4.6p: the user called 0.045 "quite large"
 * — it is now 0.015 (a third of the arm length, ~3% of the viewport
 * height across, comparable to the main engine's "+" label). */
static int cw_fill_crosshair (float *out) {
    const float nrm [3] = {0.0f, 0.0f, 1.0f};
    const float h = 0.015f;
    const float a [3] = {-h, 0.0f, 0.0f};
    const float b [3] = {h, 0.0f, 0.0f};
    const float c [3] = {0.0f, -h, 0.0f};
    const float d [3] = {0.0f, h, 0.0f};
    int n = 0;
    n = cw_vert (out, n, a, nrm);
    n = cw_vert (out, n, b, nrm);
    n = cw_vert (out, n, c, nrm);
    n = cw_vert (out, n, d, nrm);
    return n / 6;
}


/* World-axis lines through the grid origin, one contiguous pair per
 * axis so the renderer can tint each pair (X red, Y green, Z blue)
 * with one uniform color change and a 2-vertex draw offset. */
static int cw_fill_axes (float *out) {
    const float nrm [3] = {0.0f, 1.0f, 0.0f};
    const float span = 5.0f;
    const float x0 [3] = {-span, 0.0f, 0.0f};
    const float x1 [3] = { span, 0.0f, 0.0f};
    const float y0 [3] = {0.0f, 0.0f, 0.0f};
    const float y1 [3] = {0.0f, span, 0.0f};
    const float z0 [3] = {0.0f, 0.0f, -span};
    const float z1 [3] = {0.0f, 0.0f,  span};
    int n = 0;
    n = cw_vert (out, n, x0, nrm);
    n = cw_vert (out, n, x1, nrm);
    n = cw_vert (out, n, y0, nrm);
    n = cw_vert (out, n, y1, nrm);
    n = cw_vert (out, n, z0, nrm);
    n = cw_vert (out, n, z1, nrm);
    return n / 6;
}

/* ---- GL build ---------------------------------------------------------- */

static GLuint cw_compile_shader (GLenum type, const char *source) {
    GLuint shader = glCreateShader (type);
    glShaderSource (shader, 1, &source, NULL);
    glCompileShader (shader);
    GLint ok = 0;
    glGetShaderiv (shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log [1024];
        GLsizei len = 0;
        glGetShaderInfoLog (shader, (GLsizei) sizeof (log), &len, log);
        printf ("[cad] shader compile failed: %.*s\n", (int) len, log);
        glDeleteShader (shader);
        return 0;
    }
    return shader;
}

static GLuint cw_build_program (void) {
    GLuint vert = cw_compile_shader (GL_VERTEX_SHADER, CW_VERT_SRC);
    GLuint frag = cw_compile_shader (GL_FRAGMENT_SHADER, CW_FRAG_SRC);
    if ((vert == 0) || (frag == 0)) {
        if (vert) { glDeleteShader (vert); }
        if (frag) { glDeleteShader (frag); }
        return 0;
    }
    GLuint program = glCreateProgram ();
    glAttachShader (program, vert);
    glAttachShader (program, frag);
    glLinkProgram (program);
    glDeleteShader (vert);
    glDeleteShader (frag);
    GLint ok = 0;
    glGetProgramiv (program, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log [1024];
        GLsizei len = 0;
        glGetProgramInfoLog (program, (GLsizei) sizeof (log), &len, log);
        printf ("[cad] program link failed: %.*s\n", (int) len, log);
        glDeleteProgram (program);
        return 0;
    }
    return program;
}

static void cw_make_vao (const float *data, int floats, GLuint *vao,
                         GLuint *vbo, int *verts) {
    glGenVertexArrays (1, vao);
    glGenBuffers (1, vbo);
    glBindVertexArray (*vao);
    glBindBuffer (GL_ARRAY_BUFFER, *vbo);
    glBufferData (GL_ARRAY_BUFFER,
                  (GLsizeiptr) ((GLsizeiptr) floats * (GLsizeiptr) sizeof (float)),
                  data, GL_STATIC_DRAW);
    glVertexAttribPointer (0, 3, GL_FLOAT, GL_FALSE,
                           (GLsizei) (6 * sizeof (float)), (const void *) 0);
    glEnableVertexAttribArray (0);
    glVertexAttribPointer (1, 3, GL_FLOAT, GL_FALSE,
                           (GLsizei) (6 * sizeof (float)), (const void *) 12);
    glEnableVertexAttribArray (1);
    glBindVertexArray (0);
    glBindBuffer (GL_ARRAY_BUFFER, 0);
    *verts = floats / 6;
}

/* ---- matrices (column-major float[16], GL convention; self-contained
 * helpers — the window's own math, no renderer globals) ---- */

typedef float cw_mat4 [16];

static void cw_mat_identity (cw_mat4 m) {
    for (int i = 0; i < 16; i++) { m [i] = 0.0f; }
    m [0] = 1.0f; m [5] = 1.0f; m [10] = 1.0f; m [15] = 1.0f;
}

static void cw_mat_multiply (cw_mat4 out, const cw_mat4 a, const cw_mat4 b) {
    cw_mat4 result;
    for (int col = 0; col < 4; col++) {
        for (int row = 0; row < 4; row++) {
            float sum = 0.0f;
            for (int k = 0; k < 4; k++) {
                sum += a [k * 4 + row] * b [col * 4 + k];
            }
            result [col * 4 + row] = sum;
        }
    }
    for (int i = 0; i < 16; i++) { out [i] = result [i]; }
}

static void cw_mat_perspective (cw_mat4 m, float fov_y_deg, float aspect,
                                float near_z, float far_z) {
    for (int i = 0; i < 16; i++) { m [i] = 0.0f; }
    const float f = 1.0f / tanf (fov_y_deg * (float) MATH_PI / 180.0f * 0.5f);
    m [0] = f / aspect;
    m [5] = f;
    m [10] = (far_z + near_z) / (near_z - far_z);
    m [11] = -1.0f;
    m [14] = (2.0f * far_z * near_z) / (near_z - far_z);
}


/* Orthographic companion for the editor's ortho_mode. The half-height
 * is derived from the SAME fov/distance as the perspective view, so
 * toggling projection never changes the apparent zoom. */
static void cw_mat_orthographic (cw_mat4 m, float half_h, float aspect,
                                  float near_z, float far_z) {
    for (int i = 0; i < 16; i++) { m [i] = 0.0f; }
    const float h = (half_h > 0.0f) ? half_h : 1.0f;
    m [0] = 1.0f / (h * aspect);
    m [5] = 1.0f / h;
    m [10] = -2.0f / (far_z - near_z);
    m [14] = -(far_z + near_z) / (far_z - near_z);
    m [15] = 1.0f;
}

/* View matrix straight from the GATED camera basis (cad_view_forward/
 * right/up/eye): the window re-uses the math the suite pins. */
static void cw_mat_look_at (cw_mat4 m, const cad_view_camera *camera) {
    const vector3 eye = cad_view_eye (camera);
    const vector3 f = cad_view_forward (camera);
    const vector3 r = cad_view_right (camera);
    const vector3 u = cad_view_up (camera);
    m [0] = r.x; m [4] = r.y; m [8] = r.z;
    m [1] = u.x; m [5] = u.y; m [9] = u.z;
    m [2] = -f.x; m [6] = -f.y; m [10] = -f.z;
    m [3] = 0.0f; m [7] = 0.0f; m [11] = 0.0f;
    m [12] = -vector3_dot (r, eye);
    m [13] = -vector3_dot (u, eye);
    m [14] = vector3_dot (f, eye);
    m [15] = 1.0f;
}

/* Model matrix T(pos) * R(quat) * S(scale) built directly (w-first
 * quat -> rotation matrix, per-axis scale, no matrix stack). */
static void cw_mat_model (cw_mat4 m, vector3 position, vector4 orientation,
                          vector3 scale) {
    const float w = orientation.w;
    const float x = orientation.x;
    const float y = orientation.y;
    const float z = orientation.z;
    const float r00 = 1.0f - 2.0f * (y * y + z * z);
    const float r01 = 2.0f * (x * y - w * z);
    const float r02 = 2.0f * (x * z + w * y);
    const float r10 = 2.0f * (x * y + w * z);
    const float r11 = 1.0f - 2.0f * (x * x + z * z);
    const float r12 = 2.0f * (y * z - w * x);
    const float r20 = 2.0f * (x * z - w * y);
    const float r21 = 2.0f * (y * z + w * x);
    const float r22 = 1.0f - 2.0f * (x * x + y * y);
    /* column 0 = R * scale.x, etc. */
    m [0] = r00 * scale.x; m [1] = r10 * scale.x; m [2] = r20 * scale.x; m [3] = 0.0f;
    m [4] = r01 * scale.y; m [5] = r11 * scale.y; m [6] = r21 * scale.y; m [7] = 0.0f;
    m [8] = r02 * scale.z; m [9] = r12 * scale.z; m [10] = r22 * scale.z; m [11] = 0.0f;
    m [12] = position.x; m [13] = position.y; m [14] = position.z; m [15] = 1.0f;
}

/* ---- widget pixels -> the camera's aspect ------------------------------ */

static int cw_widget_pixels (int *out_w, int *out_h) {
    if (!cw_gl_area || !GTK_IS_WIDGET (cw_gl_area)) { return 0; }
    const int scale = gtk_widget_get_scale_factor (cw_gl_area);
    const int w = gtk_widget_get_width (cw_gl_area) * scale;
    const int h = gtk_widget_get_height (cw_gl_area) * scale;
    if ((w <= 0) || (h <= 0)) { return 0; }
    *out_w = w;
    *out_h = h;
    return 1;
}

/* ---- picking ----------------------------------------------------------- */

/* Nearest part under the pixel. Returns the index or -1; the hit point
 * (when picked) goes to out_point and the surface's OUTWARD normal to
 * out_normal (WP4 4.6m — RMB place touches the surface exactly along
 * it; either output pointer may be NULL). */
static int cw_pick (double px, double py, float *out_t, vector3 *out_point,
                    vector3 *out_normal) {
    int w = 0;
    int h = 0;
    if (!cw_widget_pixels (&w, &h)) { return -1; }
    cw_camera.aspect = (float) w / (float) h;
    /* pixel -> ndc: x right, y UP (screen y grows downward). */
    const float ndc_x = (float) (2.0 * px / (double) w - 1.0);
    const float ndc_y = 1.0f - (float) (2.0 * py / (double) h);
    const cad_view_ray ray = cad_view_ray_from_screen (&cw_camera, ndc_x, ndc_y);
    int best = -1;
    float best_t = 0.0f;
    for (int i = 0; i < cw_design.count; i++) {
        const mig_part *p = &cw_design.parts [i];
        int visible = 1;
        if (cad_get_visible (&cw_design, i, &visible) != cad_ok || !visible) {
            continue; /* hidden parts cannot be picked or dragged */
        }
        cad_view_hit hit;
        const mig_part_type g = cw_geom_twin (p -> type);
        if (g == mig_part_sphere) {
            hit = cad_view_pick_sphere (ray, p -> position, p -> radius);
        } else if (g == mig_part_cube) {
            hit = cad_view_pick_box (ray, p -> position, p -> half_extensions,
                                     p -> orientation);
        } else {
            hit = cad_view_pick_cylinder (ray, p -> position, p -> radius,
                                          p -> cylinder_half_length,
                                          p -> orientation);
        }
        if (hit.hit && ((best < 0) || (hit.t < best_t))) {
            best = i;
            best_t = hit.t;
            if (out_point) { *out_point = hit.point; }
            if (out_normal) { *out_normal = hit.normal; }
        }
    }
    if ((best >= 0) && out_t) { *out_t = best_t; }
    return best;
}

/* ---- status ------------------------------------------------------------ */

static const char *cw_err_name (int err) {
    switch (err) {
        case cad_ok: return "ok";
        case cad_null: return "null";
        case cad_full: return "full";
        case cad_bad_index: return "bad-index";
        case cad_bad_type: return "bad-type";
        case cad_bad_dims: return "bad-dims";
        case cad_bad_pose: return "bad-pose";
        case cad_bad_quat: return "bad-quat";
        case cad_bad_mass: return "bad-mass";
        case cad_bad_name: return "bad-name";
        case cad_bad_arg: return "bad-arg";
        case cad_io: return "io";
        case cad_empty: return "empty";
        case cad_spec_reject: return "spec-reject";
        case cad_bad_mass_mode: return "bad-mass-mode";
        case cad_nonpositive: return "nonpositive";
        case cad_not_pd: return "not-pd";
        case cad_void_grammar: return "void-grammar";
        default: return "?";
    }
}

static const char *cw_type_name (int type) {
    static const char *names [6] = {"sphere", "cube", "cylinder",
                                    "void sphere", "void cube", "void cylinder"};
    if ((type < 0) || (type > 5)) { return "?"; }
    return names [type];
}

/* WP7 7.0b: a void record shares its geometry TWIN (void_sphere uses the
 * sphere's extent/radius, etc.). These helpers normalize a void record to
 * its twin so extent/cover/dims math never mis-dispatches a cavity as a
 * cylinder. */
static mig_part_type cw_geom_twin (mig_part_type t) {
    if (t == mig_part_void_sphere) { return mig_part_sphere; }
    if (t == mig_part_void_cube)   { return mig_part_cube; }
    if (t == mig_part_void_cylinder) { return mig_part_cylinder; }
    return t;
}

static void cw_status_refresh (void) {
    if (!cw_status_label) { return; }
    const char *sel = "none";
    char selbuf [32];
    if ((cw_design.selected >= 0) && (cw_design.selected < cw_design.count)) {
        snprintf (selbuf, sizeof (selbuf), "%d %s", cw_design.selected,
                  cw_type_name (cw_design.parts [cw_design.selected].type));
        sel = selbuf;
    }
    char buf [320];
    int preset = CAD_VIEW_ISO;
    int ortho = 0;
    (void) cad_get_view_preset (&cw_design, &preset);
    (void) cad_get_ortho (&cw_design, &ortho);
    static const char *view_names [] = {"iso", "front", "back", "left",
                                        "right", "top", "bottom"};
    const char *view = (preset >= 0 && preset < CAD_VIEW_COUNT)
        ? view_names [preset] : "iso";
    snprintf (buf, sizeof (buf),
              "parts %d/%d | sel %s (%d) | place %s%s | res %s | mov %s | "
              "snap %.3g m | view %s/%s | look %s | %s",
              cw_design.count, cw_design.max_parts, sel,
              cad_selection_count (&cw_design),
              cw_place_void ? "void " : "", cw_type_name (cw_place_type),
              (cw_resize_grow > 0) ? "+" : "-",
              (cw_nudge_dir > 0) ? "+" : "-",
              (double) cw_design.snap_step, view, ortho ? "ortho" : "persp",
              cw_look_locked ? "locked" : "free", cw_design.name);
    gtk_label_set_text (GTK_LABEL (cw_status_label), buf);
}

static void cw_status_ok (const char *message) {
    if (cw_status_label) {
        gtk_label_set_text (GTK_LABEL (cw_status_label), message);
    }
    term_ok ("mpe: cad: ");
    term_out (message);
    term_out ("\n");
}

static void cw_status_err (const char *message) {
    if (cw_status_label) {
        gtk_label_set_text (GTK_LABEL (cw_status_label), message);
    }
    term_err ("mpe: cad: ");
    term_out (message);
    term_out ("\n");
}


/* The menu wrapper owns the event log; these are its visible half. */
void cad_window_report (const char *status, int bad) {
    if (!status || !*status) { return; }
    if (bad) { cw_status_err (status); } else { cw_status_ok (status); }
}

void cad_window_refresh_panels (void) {
    cw_refresh_panels ();
}

/* VIEW/ORTHO actions set editor-only state on the design; the camera
 * copies that state here. Orbit/pan/fit deliberately do NOT write back:
 * they are viewport navigation, not authored design state. */
void cad_window_sync_view_state (void) {
    if (!cw_design_ready) { return; }
    int preset = CAD_VIEW_ISO;
    int ortho = 0;
    if (cad_get_view_preset (&cw_design, &preset) != cad_ok) {
        preset = CAD_VIEW_ISO;
    }
    (void) cad_get_ortho (&cw_design, &ortho);
    cw_camera = cad_view_with_preset (cw_camera, preset);
    (void) ortho; /* read by cw_on_render from the design every frame */
}

/* ---- spec dropdown (mirrors the shared store, 4.4-panel pattern) ------- */

static void cw_refresh_dropdown (void) {
    if (!cw_spec_dropdown) { return; }
    GtkStringList *list = gtk_string_list_new (NULL);
    int count = mig_spec_store_count ();
    int keep_idx = -1;
    for (int i = 0; i < count; i++) {
        const char *name = mig_spec_store_name_at (i);
        gtk_string_list_append (list, name);
        if (strcmp (name, cw_design.name) == 0) {
            keep_idx = i;
        }
    }
    gtk_drop_down_set_model (GTK_DROP_DOWN (cw_spec_dropdown), G_LIST_MODEL (list));
    g_object_unref (list);
    if (keep_idx >= 0) {
        gtk_drop_down_set_selected (GTK_DROP_DOWN (cw_spec_dropdown),
                                    (guint) keep_idx);
    } else {
        gtk_drop_down_set_selected (GTK_DROP_DOWN (cw_spec_dropdown),
                                    GTK_INVALID_LIST_POSITION);
    }
}

/* ---- actions ----------------------------------------------------------- */

/* Save = the frozen grammar with a FULL temp-file round trip (the 4.4
 * panel pattern): emit canonical text -> write -> parse back -> stage
 * into the shared store. Write-on-success everywhere. */
static void cw_save_design (void) {
    /* WP4 4.6q: the name syncs FROM the entry before the save — the
     * stored design used to keep its build-time name when the user
     * typed a new one without pressing Enter first, so the main
     * engine's spawner showed the stale name for the fresh spec.
     * cad_set_name validates (A-Z a-z 0-9 _ -); a bad name REFUSES the
     * save — never a silent save under a stale name — with the fix in
     * the status line. Renames via the entry's activate signal (and
     * load, which re-fills the entry) keep working unchanged. */
    if (cw_name_entry) {
        const char *text = gtk_editable_get_text (GTK_EDITABLE (cw_name_entry));
        int rnc = cad_set_name (&cw_design, text);
        if (rnc != cad_ok) {
            cw_status_err ("save refused (bad-name: use A-Z a-z 0-9 _ -)");
            return;
        }
    }
    mig_spec spec;
    int rc = cad_design_to_spec (&cw_design, &spec);
    if (rc != cad_ok) {
        char buf [128];
        snprintf (buf, sizeof (buf), "save refused (%s)", cw_err_name (rc));
        cw_status_err (buf);
        return;
    }
    size_t n = 0;
    char *text = mig_spec_emit_alloc (&spec, &n);
    if (!text) {
        cw_status_err ("save refused (emit overflow)");
        return;
    }
    char path [512];
    snprintf (path, sizeof (path), "./.cad_window_%s.spec", cw_design.name);
    FILE *f = fopen (path, "w");
    if (!f) {
        free (text);
        cw_status_err ("save refused (cannot write temp spec)");
        return;
    }
    fwrite (text, 1, n, f);
    fclose (f);
    free (text);
    mig_spec parsed;
    int prc = mig_spec_parse_file (path, cw_design.max_parts, &parsed);
    remove (path);
    if (prc != mig_spec_ok) {
        char buf [128];
        snprintf (buf, sizeof (buf), "save refused (round-trip parse %d)", prc);
        cw_status_err (buf);
        return;
    }
    if (mig_spec_store_add (parsed.name, &parsed) < 0) {
        cw_status_err ("save refused (spec store full)");
        return;
    }
    cw_refresh_dropdown ();
    /* WP4 4.6p: the user's ruling — "as soon as a new object type is
     * saved that the object can be spawned in the main engine". The
     * store IS the main engine's spawn pool (the spawn gun cycles
     * 8 + store-count types and names them live), so a save is
     * spawnable on the very next cycle press; this notify also
     * refreshes the 4.4 MIG editor's dropdown if it is open. */
    mig_editor_notify_store_changed ();
    char buf [192];
    snprintf (buf, sizeof (buf), "saved %s (%d parts) -> spec store",
              parsed.name, parsed.count);
    cw_status_ok (buf);
}

/* Load = the dropdown's store spec -> the design (write-on-success:
 * a refused spec leaves the current design untouched). */
static void cw_load_selected (void) {
    if (!cw_spec_dropdown) { return; }
    const guint idx = gtk_drop_down_get_selected (GTK_DROP_DOWN (cw_spec_dropdown));
    if (idx == GTK_INVALID_LIST_POSITION) {
        cw_status_err ("load: no spec selected (store empty)");
        return;
    }
    const mig_spec *src = mig_spec_store_spec_at ((int) idx);
    if (!src) { return; }
    cad_design loaded;
    int rc = cad_design_from_spec (src, CAD_MAX_PARTS, &loaded);
    if (rc != cad_ok) {
        char buf [128];
        snprintf (buf, sizeof (buf), "load refused (%s)", cw_err_name (rc));
        cw_status_err (buf);
        return;
    }
    cw_design = loaded;
    cw_design_ready = 1;
    if (cw_name_entry) {
        gtk_editable_set_text (GTK_EDITABLE (cw_name_entry), cw_design.name);
    }
    cw_refresh_dropdown ();
    cw_refresh_panels ();
    char buf [192];
    snprintf (buf, sizeof (buf), "loaded %s (%d parts) from spec store",
              cw_design.name, cw_design.count);
    cw_status_ok (buf);
}

static void cw_rename_from_entry (void) {
    if (!cw_name_entry) { return; }
    const char *text = gtk_editable_get_text (GTK_EDITABLE (cw_name_entry));
    int rc = cad_set_name (&cw_design, text);
    if (rc != cad_ok) {
        char buf [128];
        /* WP4 4.6o: the bad-name refusal states the grammar's charset
         * — "rename refused (bad-name)" alone gave the user nothing
         * to type next. */
        if (rc == cad_bad_name) {
            snprintf (buf, sizeof (buf), "rename refused (bad-name: "
                                         "use A-Z a-z 0-9 _ -)");
        } else {
            snprintf (buf, sizeof (buf), "rename refused (%s)",
                      cw_err_name (rc));
        }
        cw_status_err (buf);
        return;
    }
    cw_refresh_dropdown ();
    char buf [192];
    snprintf (buf, sizeof (buf), "renamed to %s", cw_design.name);
    cw_status_ok (buf);
}

/* ---- the world hookup (WP4 4.6e) --------------------------------------
 * The ONLY place the 4.6 family touches the physics world. Flow: the
 * gated build seam validates the design first (cad_build -> the compose
 * refusal battery + totals for the status line), then the engine's
 * public MIG API spawns it. The RAW assembly-frame parts are handed
 * over — physics_world_add_composite composes and re-anchors
 * internally and spawns the body at the parts' COM, and the CAD frame
 * IS the world frame (y-up, floor y = 0 in both), so the composite
 * lands exactly as drawn (the drag-weld caller passes world-frame
 * parts on the same principle). Handing the pre-rebased bridge copy
 * instead would subtract the COM twice and drop the body at the
 * origin, discarding the authored placement. */
static void cw_spawn_to_world (void) {
    if (cw_design.count == 0) {
        cw_status_err ("spawn: design is empty (RMB places parts)");
        return;
    }
    mig_part bridge_parts [CAD_MAX_PARTS];
    mig_bridge bridge;
    const int rc = cad_build (&cw_design, bridge_parts, &bridge);
    if (rc != cad_ok) {
        char buf [128];
        snprintf (buf, sizeof (buf), "spawn refused (%s)", cw_err_name (rc));
        cw_status_err (buf);
        return;
    }
    /* Authored surface (material + per-part colour) travels alongside
     * the raw assembly-frame parts; the engine validates it per field. */
    mig_part_surface surfaces [CAD_MAX_PARTS];
    if (cad_export_surfaces (&cw_design, surfaces) != cad_ok) {
        cw_status_err ("spawn refused (surface export)");
        return;
    }
    physics_world *world = physics_world_get_primary ();
    const int body_index = physics_world_add_composite_surfaced (world,
                                                                 bridge_parts,
                                                                 surfaces,
                                                                 cw_design.count);
    if (body_index < 0) {
        cw_status_err ("spawn refused (engine: mass/bound window or part cap)");
        return;
    }
    char buf [256];
    snprintf (buf, sizeof (buf),
              "spawned %s: %d parts, %.4g kg, COM (%.2f, %.2f, %.2f) -> body #%d",
              cw_design.name, cw_design.count, (double) bridge.totals.mass,
              (double) bridge.totals.com.x, (double) bridge.totals.com.y,
              (double) bridge.totals.com.z, body_index);
    cw_status_ok (buf);
}

/* ---- placement helpers (WP4 4.6h; the constants are WP4 4.6m — the
 * from-scratch control purge retuned the scheme around them) ---- */

/* IJKL motion step (m per keypress, in the toggled +/- direction —
 * WP4 4.6p: IJKL is the arrows' motion twin, so it shares the resize
 * pitch 0.05 m; the 4.6m continuous 0.5 m/s nudge is gone). */
#define CW_NUDGE_STEP 0.05f
/* Arrow-key resize step (m per keypress, in the toggled +/- direction). */
#define CW_RESIZE_STEP 0.05f
/* The G one-shot's grid pitch: snap the SELECTED part to the nearest
 * multiple of this (free placement stays the default — the user's
 * "free placement, BUT with a keybind ... to place it in the nearest
 * snap" ruling). */
#define CW_SNAP_STEP 0.25f
/* RMB place reach (m): where a part lands when the ray misses both
 * parts and the floor plane. */
#define CW_PLACE_REACH 3.0f

/* Covering-sphere radius of ONE part — the same bound math
 * physics_world_add_composite enforces on whole assemblies: a sphere's
 * radius, a cube's vertex distance sqrt(hx^2+hy^2+hz^2), a cylinder's
 * sqrt(hl^2+r^2). Two parts whose centers sit exactly the sum of these
 * apart along the line of centers have TOUCHING bounds (conservative:
 * geometry may still sit a little inside for elongated shapes, but can
 * never overlap). */
static float cw_cover_radius (const mig_part *p) {
    const mig_part_type g = cw_geom_twin (p -> type);
    if (g == mig_part_sphere) { return p -> radius; }
    if (g == mig_part_cube) {
        return sqrtf (p -> half_extensions.x * p -> half_extensions.x +
                      p -> half_extensions.y * p -> half_extensions.y +
                      p -> half_extensions.z * p -> half_extensions.z);
    }
    return sqrtf (p -> cylinder_half_length * p -> cylinder_half_length +
                  p -> radius * p -> radius);
}

/* The part's LOCAL half-dims: sphere (r, r, r), cube (hx, hy, hz),
 * cylinder (hl, r, r) — the axle is local X (the engine's FTC
 * convention). Shared by the oriented-extent helpers below. */
static void cw_local_dims (const mig_part *p, float *dx, float *dy,
                           float *dz) {
    const mig_part_type g = cw_geom_twin (p -> type);
    if (g == mig_part_sphere) {
        *dx = p -> radius; *dy = p -> radius; *dz = p -> radius;
        return;
    }
    if (g == mig_part_cube) {
        *dx = p -> half_extensions.x;
        *dy = p -> half_extensions.y;
        *dz = p -> half_extensions.z;
        return;
    }
    *dx = p -> cylinder_half_length;
    *dy = p -> radius;
    *dz = p -> radius;
}

/* ---- Phase 2: feature tree + property panel -------------------------
 * The tree and the panel are pure views of cw_design. Every widget edit
 * calls a model verb (never a struct poke), publishes one event, and
 * rebuilds the views. Selection is shell state, so clicks do not consume
 * undo; visibility/lock/name/colour/pose are authored/editor state with
 * the model's own undo semantics.
 */

/* The Phase 3 tool helpers already publish the canonical one-line status
 * (including rc); do not format it twice or push two events. */
static void cw_ui_status_text (const char *text, int rc) {
    if (!text || !*text) { return; }
    if (rc == cad_ok) {
        cw_status_ok (text);
        event_log_push (log_info, "CAD panel: %s", text);
    } else {
        cw_status_err (text);
        event_log_push (log_warn, "CAD panel: %s", text);
    }
}

static void cw_ui_status (const char *what, int rc) {
    char buf [192];
    snprintf (buf, sizeof (buf), "%s (rc=%d)", what, rc);
    cw_ui_status_text (buf, rc);
}

static void cw_on_tree_press (GtkGestureClick *gesture, gint n_press,
                              gdouble x, gdouble y, gpointer user_data) {
    (void) n_press;
    (void) x;
    (void) y;
    const guint button = gtk_gesture_single_get_current_button (
        GTK_GESTURE_SINGLE (gesture));
    if (button != 1 || !cw_design_ready) { return; }
    const int idx = GPOINTER_TO_INT (user_data);
    if (idx < 0 || idx >= cw_design.count) { return; }
    const GdkModifierType state = gtk_event_controller_get_current_event_state (
        GTK_EVENT_CONTROLLER (gesture));
    const int rc = (state & GDK_CONTROL_MASK) ? cad_select_toggle (&cw_design, idx)
        : (state & GDK_SHIFT_MASK) ? cad_select_add (&cw_design, idx)
        : (cad_select_clear (&cw_design) == cad_ok
           ? cad_select (&cw_design, idx) : cad_bad_arg);
    if (rc == cad_ok) {
        char buf [96];
        snprintf (buf, sizeof (buf), "selected part %d", idx);
        event_log_push (log_info, "CAD panel: %s", buf);
    }
    cw_refresh_panels ();
}

static void cw_on_vis_toggle (GtkToggleButton *button, gpointer user_data) {
    if (cw_tree_syncing || !cw_design_ready) { return; }
    const int idx = GPOINTER_TO_INT (user_data);
    const int rc = cad_set_visible (&cw_design, idx,
                                    gtk_toggle_button_get_active (button) ? 1 : 0);
    cw_ui_status (gtk_toggle_button_get_active (button)
                  ? "show part" : "hide part", rc);
    cw_refresh_panels ();
}

static void cw_on_lock_toggle (GtkToggleButton *button, gpointer user_data) {
    if (cw_tree_syncing || !cw_design_ready) { return; }
    const int idx = GPOINTER_TO_INT (user_data);
    const int rc = cad_set_locked (&cw_design, idx,
                                   gtk_toggle_button_get_active (button) ? 1 : 0);
    cw_ui_status (gtk_toggle_button_get_active (button)
                  ? "lock part" : "unlock part", rc);
    cw_refresh_panels ();
}

static void cw_on_prop_name (GtkEntry *entry, gpointer user_data) {
    (void) user_data;
    if (!cw_design_ready || cw_design.selected < 0 ||
        cw_design.selected >= cw_design.count) { return; }
    /* An empty entry CLEARS the per-part tag — the model's documented
     * contract, and the v2 grammar omits the token for an empty name. */
    const int rc = cad_set_part_name (&cw_design, cw_design.selected,
                                      gtk_editable_get_text (GTK_EDITABLE (entry)));
    cw_ui_status ("part name", rc);
    cw_refresh_panels ();
}

static void cw_on_prop_color (GObject *source, GParamSpec *pspec,
                              gpointer user_data) {
    (void) pspec;
    (void) user_data;
    if (cw_prop_syncing || !cw_design_ready || cw_design.selected < 0 ||
        cw_design.selected >= cw_design.count) { return; }
    const GdkRGBA *rgba = gtk_color_dialog_button_get_rgba (
        GTK_COLOR_DIALOG_BUTTON (source));
    if (!rgba) { return; }
    const vector3 color = {(float) rgba -> red, (float) rgba -> green,
                           (float) rgba -> blue};
    const int rc = cad_set_part_color (&cw_design, cw_design.selected, color);
    cw_ui_status ("part colour", rc);
}

static void cw_on_prop_flag (GtkToggleButton *button, gpointer user_data) {
    const int visible_action = GPOINTER_TO_INT (user_data);
    if (cw_prop_syncing || !cw_design_ready || cw_design.selected < 0 ||
        cw_design.selected >= cw_design.count) { return; }
    const int idx = cw_design.selected;
    const int value = gtk_toggle_button_get_active (button) ? 1 : 0;
    const int rc = visible_action
        ? cad_set_visible (&cw_design, idx, value)
        : cad_set_locked (&cw_design, idx, value);
    cw_ui_status (visible_action
                  ? (value ? "show part" : "hide part")
                  : (value ? "lock part" : "unlock part"), rc);
    cw_refresh_panels ();
}

static void cw_on_pos_spin (GtkSpinButton *spin, gpointer user_data) {
    if (cw_prop_syncing || !cw_design_ready || cw_design.selected < 0 ||
        cw_design.selected >= cw_design.count) { return; }
    const int axis = GPOINTER_TO_INT (user_data);
    vector3 pos = cw_design.parts [cw_design.selected].position;
    const float *slot = (axis == 0) ? &pos.x : (axis == 1) ? &pos.y : &pos.z;
    const float old = *slot;
    if (axis == 0) { pos.x = (float) gtk_spin_button_get_value (spin); }
    else if (axis == 1) { pos.y = (float) gtk_spin_button_get_value (spin); }
    else { pos.z = (float) gtk_spin_button_get_value (spin); }
    const int rc = cad_set_position (&cw_design, cw_design.selected, pos);
    if (rc != cad_ok) {
        cw_prop_syncing = 1;
        gtk_spin_button_set_value (spin, old); /* refused: never show a lie */
        cw_prop_syncing = 0;
    }
    cw_ui_status ("part position", rc);
}

/* ---- Phase 3: subtract tools + derived analysis -----------------------
 * The widgets only collect numbers. The headless tool helpers choose the
 * verb, validate, publish the status and take the single undo slot; this
 * file never calls cad_subtract_* or recomputes an analysis formula. */
static void cw_on_subtract_box (GtkButton *button, gpointer user_data) {
    (void) button;
    (void) user_data;
    if (!cw_design_ready || !cw_tool_target) { return; }
    const int target = (int) gtk_spin_button_get_value (
        GTK_SPIN_BUTTON (cw_tool_target));
    vector3 center = {0.0f, 0.0f, 0.0f};
    vector3 half = {0.0f, 0.0f, 0.0f};
    for (int a = 0; a < 3; a++) {
        const float v = (float) gtk_spin_button_get_value (
            GTK_SPIN_BUTTON (cw_tool_center [a]));
        if (a == 0) { center.x = v; half.x = (float) gtk_spin_button_get_value (
            GTK_SPIN_BUTTON (cw_tool_half [a])); }
        else if (a == 1) { center.y = v; half.y = (float) gtk_spin_button_get_value (
            GTK_SPIN_BUTTON (cw_tool_half [a])); }
        else { center.z = v; half.z = (float) gtk_spin_button_get_value (
            GTK_SPIN_BUTTON (cw_tool_half [a])); }
    }
    char status [192];
    const int rc = cad_menu_tool_subtract_box (
        &cw_design, target, center, half, status, sizeof (status));
    cw_ui_status_text (status, rc);
    cw_refresh_panels ();
    if (cw_gl_area) { gtk_gl_area_queue_render (GTK_GL_AREA (cw_gl_area)); }
}

static void cw_on_subtract_sphere (GtkButton *button, gpointer user_data) {
    (void) button;
    (void) user_data;
    if (!cw_design_ready || !cw_tool_target || !cw_tool_radius) { return; }
    const int target = (int) gtk_spin_button_get_value (
        GTK_SPIN_BUTTON (cw_tool_target));
    vector3 center = {0.0f, 0.0f, 0.0f};
    for (int a = 0; a < 3; a++) {
        const float v = (float) gtk_spin_button_get_value (
            GTK_SPIN_BUTTON (cw_tool_center [a]));
        if (a == 0) { center.x = v; }
        else if (a == 1) { center.y = v; }
        else { center.z = v; }
    }
    const float radius = (float) gtk_spin_button_get_value (
        GTK_SPIN_BUTTON (cw_tool_radius));
    char status [192];
    const int rc = cad_menu_tool_subtract_sphere (
        &cw_design, target, center, radius, status, sizeof (status));
    cw_ui_status_text (status, rc);
    cw_refresh_panels ();
    if (cw_gl_area) { gtk_gl_area_queue_render (GTK_GL_AREA (cw_gl_area)); }
}

static void cw_refresh_panels (void) {
    if (!cw_tree || !cw_design_ready) { return; }
    cw_tree_syncing = 1;
    gtk_list_box_remove_all (GTK_LIST_BOX (cw_tree));
    for (int i = 0; i < cw_design.count; i++) {
        const mig_part *p = &cw_design.parts [i];
        char name [MIG_SPEC_NAME_LEN];
        char text [192];
        name [0] = '\0';
        (void) cad_get_part_name (&cw_design, i, name, (int) sizeof (name));
        snprintf (text, sizeof (text), "#%d  %s%s", i, cw_type_name (p -> type),
                  name [0] ? "  " : "");
        if (name [0]) { strncat (text, name, sizeof (text) - strlen (text) - 1); }
        GtkWidget *label = gtk_label_new (text);
        gtk_label_set_xalign (GTK_LABEL (label), 0.0f);
        gtk_widget_set_hexpand (label, TRUE);
        int flag = 0;
        (void) cad_get_visible (&cw_design, i, &flag);
        GtkWidget *vis = gtk_check_button_new_with_label ("V");
        gtk_toggle_button_set_active (GTK_TOGGLE_BUTTON (vis), flag != 0);
        gtk_widget_set_tooltip_text (vis, "Visible (editor-only)");
        g_signal_connect (vis, "toggled", G_CALLBACK (cw_on_vis_toggle),
                          GINT_TO_POINTER (i));
        (void) cad_get_locked (&cw_design, i, &flag);
        GtkWidget *lock = gtk_check_button_new_with_label ("L");
        gtk_toggle_button_set_active (GTK_TOGGLE_BUTTON (lock), flag != 0);
        gtk_widget_set_tooltip_text (lock, "Locked: refuse edits (editor-only)");
        g_signal_connect (lock, "toggled", G_CALLBACK (cw_on_lock_toggle),
                          GINT_TO_POINTER (i));
        GtkWidget *box = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
        gtk_box_append (GTK_BOX (box), label);
        gtk_box_append (GTK_BOX (box), vis);
        gtk_box_append (GTK_BOX (box), lock);
        GtkWidget *row = gtk_list_box_row_new ();
        gtk_list_box_row_set_child (GTK_LIST_BOX_ROW (row), box);
        if (cad_selection_contains (&cw_design, i) || i == cw_design.selected) {
            gtk_widget_add_css_class (row, "cad-selected");
        }
        GtkGesture *click = gtk_gesture_click_new ();
        gtk_gesture_single_set_button (GTK_GESTURE_SINGLE (click), 0);
        g_signal_connect (click, "pressed", G_CALLBACK (cw_on_tree_press),
                          GINT_TO_POINTER (i));
        gtk_widget_add_controller (row, GTK_EVENT_CONTROLLER (click));
        gtk_list_box_append (GTK_LIST_BOX (cw_tree), row);
    }
    cw_tree_syncing = 0;

    /* Derived analysis is a pure readout of the ONE design. The dedicated
     * report helper owns its format; the panel never caches numbers. */
    if (cw_analysis_label) {
        char report [CAD_MENU_REPORT_MIN_CAP + 128];
        if (cad_menu_analysis_report (
                &cw_design, report, sizeof (report)) == cad_ok) {
            gtk_label_set_text (GTK_LABEL (cw_analysis_label), report);
        } else {
            gtk_label_set_text (GTK_LABEL (cw_analysis_label), "-");
        }
    }
    if (cw_tool_target) {
        const int target = (cw_design.selected >= 0 &&
                            cw_design.selected < cw_design.count)
            ? cw_design.selected : 0;
        gtk_spin_button_set_value (GTK_SPIN_BUTTON (cw_tool_target),
                                   (gdouble) target);
    }

    const int idx = cw_design.selected;
    const int valid = cw_design_ready && idx >= 0 && idx < cw_design.count;
    cw_prop_syncing = 1;
    gtk_widget_set_sensitive (cw_prop_name, valid);
    gtk_widget_set_sensitive (cw_prop_color, valid);
    for (int a = 0; a < 3; a++) {
        gtk_widget_set_sensitive (cw_prop_pos [a], valid);
    }
    gtk_widget_set_sensitive (cw_prop_visible, valid);
    gtk_widget_set_sensitive (cw_prop_locked, valid);
    if (!valid) {
        gtk_label_set_text (GTK_LABEL (cw_prop_title), "No part selected");
        gtk_label_set_text (GTK_LABEL (cw_prop_detail),
                            "Click a feature, or Shift/Ctrl-click for multi-select");
        gtk_label_set_text (GTK_LABEL (cw_prop_dims), "-");
        gtk_label_set_text (GTK_LABEL (cw_prop_mass), "-");
        gtk_editable_set_text (GTK_EDITABLE (cw_prop_name), "");
        gtk_toggle_button_set_active (GTK_TOGGLE_BUTTON (cw_prop_visible), FALSE);
        gtk_toggle_button_set_active (GTK_TOGGLE_BUTTON (cw_prop_locked), FALSE);
        cw_prop_syncing = 0;
        return;
    }
    const mig_part *p = &cw_design.parts [idx];
    char buf [256];
    snprintf (buf, sizeof (buf), "#%d  %s", idx, cw_type_name (p -> type));
    gtk_label_set_text (GTK_LABEL (cw_prop_title), buf);
    char tag [MIG_SPEC_NAME_LEN];
    tag [0] = '\0';
    (void) cad_get_part_name (&cw_design, idx, tag, (int) sizeof (tag));
    snprintf (buf, sizeof (buf), "group %d  |  selected %d/%d%s%s",
              cw_design.group_id [idx], cad_selection_count (&cw_design),
              cw_design.count, tag [0] ? "  |  " : "", tag [0] ? tag : "");
    gtk_label_set_text (GTK_LABEL (cw_prop_detail), buf);
    gtk_editable_set_text (GTK_EDITABLE (cw_prop_name), tag);
    const float pos [3] = {p -> position.x, p -> position.y, p -> position.z};
    for (int a = 0; a < 3; a++) {
        gtk_spin_button_set_value (GTK_SPIN_BUTTON (cw_prop_pos [a]), pos [a]);
    }
    float dx = 0.0f, dy = 0.0f, dz = 0.0f;
    cw_local_dims (p, &dx, &dy, &dz);
    snprintf (buf, sizeof (buf), "dims (local)  %.3g x %.3g x %.3g m",
              (double) dx, (double) dy, (double) dz);
    gtk_label_set_text (GTK_LABEL (cw_prop_dims), buf);
    double mass = 0.0;
    if (mig_part_mass (p, &mass) != mig_compose_ok) { mass = 0.0; }
    snprintf (buf, sizeof (buf), "mass  %.6g kg%s", mass,
              p -> type >= mig_part_void_sphere ? "  (void: signed)" : "");
    gtk_label_set_text (GTK_LABEL (cw_prop_mass), buf);
    int flag = 0;
    (void) cad_get_visible (&cw_design, idx, &flag);
    gtk_toggle_button_set_active (GTK_TOGGLE_BUTTON (cw_prop_visible), flag != 0);
    (void) cad_get_locked (&cw_design, idx, &flag);
    gtk_toggle_button_set_active (GTK_TOGGLE_BUTTON (cw_prop_locked), flag != 0);
    vector3 color = {0.5f, 0.5f, 0.5f};
    if (cad_get_part_color (&cw_design, idx, &color) != cad_ok) {
        color = (vector3) {0.5f, 0.5f, 0.5f};
    }
    const GdkRGBA rgba = {(double) color.x, (double) color.y,
                          (double) color.z, 1.0};
    gtk_color_dialog_button_set_rgba (GTK_COLOR_DIALOG_BUTTON (cw_prop_color),
                                      &rgba);
    cw_prop_syncing = 0;
}

/* World-Y half-extents at the CURRENT orientation: the absolute values
 * of rotation-matrix rows 1 (down) and 2 (up) dotted with the part's
 * local half-dims. For the engine's (w,x,y,z) quaternion:
 * r10 = 2(xy+wz), r11 = 1-2(x^2+z^2), r12 = 2(yz-wx); r20 = 2(xz-wy),
 * r21 = 2(yz+wx), r22 = 1-2(x^2+y^2). A part placed at y =
 * down-extent rests exactly ON the floor for any orientation;
 * center + up-extent is its top surface. */
static float cw_down_extent (const mig_part *p) {
    const float x = (float) p -> orientation.x;
    const float y = (float) p -> orientation.y;
    const float z = (float) p -> orientation.z;
    const float w = (float) p -> orientation.w;
    const float r10 = 2.0f * (x * y + w * z);
    const float r11 = 1.0f - 2.0f * (x * x + z * z);
    const float r12 = 2.0f * (y * z - w * x);
    float dx = 0.0f;
    float dy = 0.0f;
    float dz = 0.0f;
    cw_local_dims (p, &dx, &dy, &dz);
    return fabsf (r10) * dx + fabsf (r11) * dy + fabsf (r12) * dz;
}

static float cw_up_extent (const mig_part *p) {
    const float x = (float) p -> orientation.x;
    const float y = (float) p -> orientation.y;
    const float z = (float) p -> orientation.z;
    const float w = (float) p -> orientation.w;
    const float r20 = 2.0f * (x * z - w * y);
    const float r21 = 2.0f * (y * z + w * x);
    const float r22 = 1.0f - 2.0f * (x * x + y * y);
    float dx = 0.0f;
    float dy = 0.0f;
    float dz = 0.0f;
    cw_local_dims (p, &dx, &dy, &dz);
    return fabsf (r20) * dx + fabsf (r21) * dy + fabsf (r22) * dz;
}

/* The oriented XZ footprint half-extents along world X and world Z
 * (|row 0| and |row 2| dotted with the local dims) — the
 * support-overlap test for the drop rest (per-axis extents, tighter
 * than a circumscribing circle: a sphere's footprint stays its disc
 * radius whatever the orientation). */
static void cw_xz_extents (const mig_part *p, float *ex, float *ez) {
    const float x = (float) p -> orientation.x;
    const float y = (float) p -> orientation.y;
    const float z = (float) p -> orientation.z;
    const float w = (float) p -> orientation.w;
    const float r00 = 1.0f - 2.0f * (y * y + z * z);
    const float r01 = 2.0f * (x * y - w * z);
    const float r02 = 2.0f * (x * z + w * y);
    const float r20 = 2.0f * (x * z - w * y);
    const float r21 = 2.0f * (y * z + w * x);
    const float r22 = 1.0f - 2.0f * (x * x + y * y);
    float dx = 0.0f;
    float dy = 0.0f;
    float dz = 0.0f;
    cw_local_dims (p, &dx, &dy, &dz);
    *ex = fabsf (r00) * dx + fabsf (r01) * dy + fabsf (r02) * dz;
    *ez = fabsf (r20) * dx + fabsf (r21) * dy + fabsf (r22) * dz;
}

/* The window's weld-on-drop test (the drag_weld S4c rule ported):
 * TRUE when the part's covering bound touches or overlaps ANOTHER
 * part's — centers within the sum of the covering radii, plus
 * CW_WELD_EPS touch tolerance. The engine welds a dropped body whose
 * covering sphere overlaps another AT THAT POSE; here the design is
 * already one composite, so "joined" means the release keeps the pose
 * (no settle). The magnet placed at the EXACT touch distance and RMB
 * place still does (hit normal x extent), so touch counts (the engine
 * needs a real push-in; a place-on-surface IS the push-in). */
#define CW_WELD_EPS 1e-3f
static int cw_joined (int idx) {
    const mig_part *p = &cw_design.parts [idx];
    const float r_p = cw_cover_radius (p);
    for (int i = 0; i < cw_design.count; i++) {
        if (i == idx) { continue; }
        const vector3 delta = vector3_subtraction (
            p -> position, cw_design.parts [i].position);
        if (vector3_length (delta) <=
            (r_p + cw_cover_radius (&cw_design.parts [i]) + CW_WELD_EPS)) {
            return 1;
        }
    }
    return 0;
}

/* The drop rest height (center y) for a part: the highest supporter
 * below it — another part whose oriented top is at/below the part's
 * bottom AND whose oriented XZ footprint overlaps the part's (per-axis
 * extents; tangent counts, conservative and stable) — plus the part's
 * oriented down-extent; the floor (y = 0) otherwise. Computed once at
 * release; supporters don't move during the fall. */
static float cw_rest_y_for (int idx) {
    const mig_part *p = &cw_design.parts [idx];
    const float bottom = p -> position.y - cw_down_extent (p);
    float ex_p = 0.0f;
    float ez_p = 0.0f;
    cw_xz_extents (p, &ex_p, &ez_p);
    float best_top = 0.0f; /* the floor */
    for (int i = 0; i < cw_design.count; i++) {
        if (i == idx) { continue; }
        const mig_part *n = &cw_design.parts [i];
        const float top = n -> position.y + cw_up_extent (n);
        if (top > bottom + CW_WELD_EPS) { continue; } /* not below me */
        float ex_n = 0.0f;
        float ez_n = 0.0f;
        cw_xz_extents (n, &ex_n, &ez_n);
        const float adx = fabsf (p -> position.x - n -> position.x);
        const float adz = fabsf (p -> position.z - n -> position.z);
        if ((adx > ex_p + ex_n) || (adz > ez_p + ez_n)) { continue; }
        if (top > best_top) { best_top = top; }
    }
    return best_top + cw_down_extent (p);
}

/* Write a position with the grid snap bypassed for THIS write (the
 * model reads snap_step per call — the G-off semantics): landings,
 * exact touches and lifts are surface truths and must be EXACT, while
 * the snap stays honored for every other write. A drop that hovers one
 * snap step over the floor reads broken; a drag that quantizes reads as
 * the grid. */
static void cw_write_exact (int idx, vector3 position) {
    const float saved = cw_design.snap_step;
    cw_design.snap_step = 0.0f;
    cad_set_position (&cw_design, idx, position);
    cw_design.snap_step = saved;
}

/* The settle's gravity magnitude: the world's own gravity (config
 * world.gravity, negative = down — the window matches the world it
 * spawns into), floored at a small positive value so a zeroed config
 * still settles instead of falling forever. */
static float cw_gravity (void) {
    float g = -g_cfg.world.gravity;
    if ((!isfinite (g)) || (g < 0.5f)) { g = 9.81f; }
    return g;
}

/* Carry floor clamp: the raw y, but never below the grabbed part's
 * oriented down-extent. With grid snap on, the model rounds the
 * written position — pass at least the first snap MULTIPLE at or
 * above the floor rest (a multiple is snap-invariant) so the rounding
 * can never dip the part under the floor. */
static float cw_carry_clamp_y (float raw_y) {
    float y = (raw_y < cw_drag_floor_y) ? cw_drag_floor_y : raw_y;
    const float step = cw_design.snap_step;
    if (step > 0.0f) {
        const float y_min = ceilf (cw_drag_floor_y / step) * step;
        if (y < y_min) { y = y_min; }
    }
    return y;
}

/* The carry target from a SCREEN-CENTER ray in NDC (0, 0) while the
 * pointer is locked: the part rides the crosshair ray at the grabbed
 * depth (t along the UNIT direction) plus the frozen grip offset —
 * the drag_weld_tick math ported to the crosshair. Magnet-adjusted
 * targets are written EXACT (the touch must survive the model's snap
 * rounding for the weld-on-drop rule to hold at release); plain
 * carries honor the grid. */
static void cw_carry_apply_ndc (float ndc_x, float ndc_y) {
    int w = 0;
    int h = 0;
    if (!cw_widget_pixels (&w, &h)) { return; }
    cw_camera.aspect = (float) w / (float) h;
    const cad_view_ray ray = cad_view_ray_from_screen (&cw_camera, ndc_x, ndc_y);
    vector3 target = vector3_addition (
        vector3_scaling (ray.direction, cw_drag_t), cw_drag_offset);
    target = vector3_addition (ray.origin, target);
    /* WP4 4.6m: the magnet branches are gone with the M keybind — free
     * placement is the rule now, and the floor clamp still wins. */
    target.y = cw_carry_clamp_y (target.y);
    cad_set_position (&cw_design, cw_drag_part, target);
}

/* The unlocked (cursor-driven) flavor: pixels -> NDC, then the same
 * apply. Called from the motion handler AND the tick — the
 * every-frame follow (zoom mid-carry keeps the part glued). */
static void cw_carry_update (double x, double y) {
    int w = 0;
    int h = 0;
    if (!cw_widget_pixels (&w, &h)) { return; }
    const float ndc_x = (float) (2.0 * x / (double) w - 1.0);
    const float ndc_y = 1.0f - (float) (2.0 * y / (double) h);
    cw_carry_apply_ndc (ndc_x, ndc_y);
}

/* Land a settling part: write the rest height EXACTLY, report, clear
 * the slot (and the mode if the settle owned it). */
static void cw_settle_finish (void) {
    if (cw_settle_part < 0) { return; }
    const mig_part *p = &cw_design.parts [cw_settle_part];
    vector3 pos = p -> position;
    pos.y = cw_settle_rest_y;
    cw_write_exact (cw_settle_part, pos);
    char buf [128];
    snprintf (buf, sizeof (buf), "settled at y=%.3g",
              (double) cw_settle_rest_y);
    cw_status_ok (buf);
    cw_settle_part = -1;
    if (cw_mode == CW_MODE_SETTLING) { cw_mode = CW_MODE_IDLE; }
}

/* Release of a carried part — the S4c drop rule ported to the design:
 * covering bounds touching/overlapping another part = the pose JOINS
 * the composite (the weld rule; stays exactly where placed); free
 * space = the part FALLS. The engine zeroes the carried body's
 * velocity every frame while held, so its release is a pure vertical
 * fall — the settle is the same: straight down from the release
 * height to the support rest (cw_rest_y_for), integrated in the tick
 * at the world's own gravity. */
static void cw_release_carry (void) {
    const int idx = cw_drag_part;
    cw_drag_part = -1;
    cw_mode = CW_MODE_IDLE;
    if (idx < 0) { return; }
    if (cw_joined (idx)) {
        cw_status_ok ("dropped: joined at the touch (weld rule)");
        return;
    }
    cw_settle_part = idx;
    cw_settle_y = cw_design.parts [idx].position.y;
    cw_settle_v = 0.0f;
    cw_settle_rest_y = cw_rest_y_for (idx);
    cw_mode = CW_MODE_SETTLING;
    if (cw_settle_y <= cw_settle_rest_y) {
        cw_settle_finish (); /* released at/below rest: land instantly */
        return;
    }
    cw_status_ok ("dropped: falling to rest");
}

/* The settle frame: gravity in, integrate down, land at the rest.
 * The fall writes EXACT positions (gravity is a surface truth; the
 * grid governs placement, not physics). */
static void cw_settle_tick (float dt) {
    if (cw_settle_part < 0) {
        cw_mode = CW_MODE_IDLE;
        return;
    }
    cw_settle_v -= cw_gravity () * dt;
    cw_settle_y += cw_settle_v * dt;
    if (cw_settle_y <= cw_settle_rest_y) {
        cw_settle_finish ();
        return;
    }
    const mig_part *p = &cw_design.parts [cw_settle_part];
    vector3 pos = p -> position;
    pos.y = cw_settle_y;
    cw_write_exact (cw_settle_part, pos);
}

/* ---- WP4 4.6m: the from-scratch control actions ------------------------
 * The purge replaced the old keyboard verbs with four mouse/keyboard
 * actions over the SAME model: the direct IJKL carry nudge, the
 * slot-safe delete, the RMB exact-touch place, the arrow resize and
 * the G one-shot snap. */

/* IJKL: the ARROWS' motion twin (WP4 4.6p — the user's ruling: "make
 * ijkl like the arrows keys (ikl toggles x y z motion, j toggles
 * increase or decrease)"). I = x, K = y, L = z; J toggles
 * cw_nudge_dir (+1/-1, shown as "mov +/-"), exactly Left for the
 * resize. One CW_NUDGE_STEP (0.05 m — the resize pitch) per press in
 * the toggled direction, EVENT-DRIVEN like the arrows (no latches;
 * key repeat fires repeated steps; NOT lock-gated; the settle guard
 * lives in the keybind switch — a nudge under the fall would fight
 * the settle's own writes).
 *
 * WHILE CARRYING the axis step folds into the GRIP OFFSET
 * (cw_drag_offset — a world-space vector), so it survives the
 * every-frame ray recompute; the apply's floor clamp still wins
 * (the floor rule). WHILE FREE it moves the SELECTED part: the step
 * writes EXACT (cw_write_exact — snap bypassed, a direct move is a
 * surface truth, like the G lift) and the floor wins after (the
 * resize lift rule via cw_rest_y_for). Silent with nothing selected
 * and not carrying. */
static void cw_nudge_axis (int axis) {
    const float step = CW_NUDGE_STEP * (float) cw_nudge_dir;
    vector3 delta = {0.0f, 0.0f, 0.0f};
    if (axis == 0) { delta.x = step; }
    else if (axis == 1) { delta.y = step; }
    else { delta.z = step; }
    if ((cw_mode == CW_MODE_CARRY) && (cw_drag_part >= 0)) {
        cw_drag_offset = vector3_addition (cw_drag_offset, delta);
        cw_status_refresh ();
        return;
    }
    if (cw_design.selected < 0) { return; }
    const int idx = cw_design.selected;
    int locked = 0;
    if (cad_get_locked (&cw_design, idx, &locked) == cad_ok && locked) {
        cw_status_err ("move refused (part locked)");
        return;
    }
    vector3 pos = vector3_addition (cw_design.parts [idx].position, delta);
    cw_write_exact (idx, pos);
    const mig_part *q = &cw_design.parts [idx];
    const float rest = cw_rest_y_for (idx);
    if (q -> position.y < rest) {
        pos = q -> position;
        pos.y = rest;
        cw_write_exact (idx, pos);
    }
    cw_refresh_panels ();
    cw_status_refresh ();
}

/* Delete a part by INDEX, retargeting (or cancelling) the carry and
 * settle slots BEFORE the model shifts indices — cad_delete moves
 * every higher part down one, and a slot pointing past the shift
 * would edit the wrong part (the keyboard verbs' mid-motion guard,
 * now applied to the mouse verbs too: the 4.6j MMB-mid-carry hazard
 * closes here). Deleting the carried part cancels the carry (the LMB
 * release then finds no carry); deleting the settling part cancels
 * the fall. */
static void cw_delete_index (int idx) {
    if ((idx < 0) || (idx >= cw_design.count)) { return; }
    if (cw_drag_part == idx) {
        cw_drag_part = -1;
        if (cw_mode == CW_MODE_CARRY) { cw_mode = CW_MODE_IDLE; }
    } else if (cw_drag_part > idx) {
        cw_drag_part--;
    }
    if (cw_settle_part == idx) {
        cw_settle_part = -1;
        if (cw_mode == CW_MODE_SETTLING) { cw_mode = CW_MODE_IDLE; }
    } else if (cw_settle_part > idx) {
        cw_settle_part--;
    }
    int rc = cad_delete (&cw_design, idx);
    if (rc != cad_ok) {
        char buf [128];
        snprintf (buf, sizeof (buf), "delete refused (%s)", cw_err_name (rc));
        cw_status_err (buf);
    } else {
        cw_refresh_panels ();
    }
    cw_status_refresh ();
}

/* MMB while unlocked: destroy the SELECTION (there is no crosshair
 * while the cursor is visible). Nothing selected: no-op (a middle
 * click on empty space destroys nothing, like the engine's). */
static void cw_delete_selected (void) {
    if ((cw_design.selected < 0) || (cw_design.selected >= cw_design.count)) {
        return;
    }
    cw_delete_index (cw_design.selected);
}

/* MMB while locked: destroy the part UNDER THE CROSSHAIR (the user's
 * "middle click to destroy the object" — the engine's middle-click
 * remove, crosshair-aimed). A miss destroys nothing (the selection
 * survives; a delete on every aiming miss would surprise). */
static void cw_crosshair_delete (void) {
    int w = 0;
    int h = 0;
    if (!cw_widget_pixels (&w, &h)) { return; }
    const int picked = cw_pick ((double) w * 0.5, (double) h * 0.5,
                                NULL, NULL, NULL);
    if (picked < 0) { return; }
    cw_delete_index (picked);
}

/* The part's supporting extent along a WORLD direction at IDENTITY
 * orientation — the support function value: a sphere's radius; a box's
 * |n| dotted with the half extensions; a cylinder |n.x| x the half
 * length (the axle is LOCAL X) plus radius x the YZ magnitude. RMB
 * place puts the new part's center this far along the hit normal, so
 * its bound TOUCHES the hit surface exactly (the magnet's exact-touch
 * rule, which the weld-on-drop release honors). */
static float cw_extent_along (const mig_part *p, vector3 normal) {
    const mig_part_type g = cw_geom_twin (p -> type);
    if (g == mig_part_sphere) { return p -> radius; }
    if (g == mig_part_cube) {
        return fabsf (normal.x) * p -> half_extensions.x +
               fabsf (normal.y) * p -> half_extensions.y +
               fabsf (normal.z) * p -> half_extensions.z;
    }
    return fabsf (normal.x) * p -> cylinder_half_length +
           p -> radius * sqrtf (normal.y * normal.y +
                                normal.z * normal.z);
}

/* RMB: PLACE the picker shape (cw_place_type) at the aim point — the
 * crosshair while locked, the cursor ray while unlocked. No-op while
 * a carry is live (the carried part sits at the aim point; a place
 * there would double-book the spot). ON a part surface the new
 * part's center is the hit point PLUS the outward normal scaled by
 * the new part's extent along it — it TOUCHES the surface exactly
 * (the weld rule then holds on any later drop). On empty space it
 * rests on the floor plane (y = 0) under the ray, or floats
 * CW_PLACE_REACH out when the ray never meets the floor. The floor
 * wins: a place never dips under its own rest height (the lift
 * breaks an under-floor touch — documented, the floor is the harder
 * truth). The standing dims (the 4.6h spawn set): sphere r 0.25,
 * cube 0.25^3, cylinder r 0.25 / hl 0.5 — identity orientation, the
 * spec grammar's default pose (the standing-vs-lying spawn ruling
 * stays deferred). */
static void cw_place_part (double px, double py) {
    if (cw_mode == CW_MODE_CARRY) { return; }
    int w = 0;
    int h = 0;
    if (!cw_widget_pixels (&w, &h)) { return; }
    cw_camera.aspect = (float) w / (float) h;
    const float ndc_x = (float) (2.0 * px / (double) w - 1.0);
    const float ndc_y = 1.0f - (float) (2.0 * py / (double) h);
    const cad_view_ray ray = cad_view_ray_from_screen (&cw_camera, ndc_x, ndc_y);
    mig_part proto;
    memset (&proto, 0, sizeof (proto));
    const mig_part_type base = (mig_part_type) cw_place_type;
    proto.type = cw_place_void ? (mig_part_type) (base + mig_part_void_sphere) : base;
    proto.orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
    if (base == mig_part_sphere) {
        proto.radius = 0.25f;
    } else if (base == mig_part_cube) {
        proto.half_extensions = (vector3) {0.25f, 0.25f, 0.25f};
    } else {
        proto.radius = 0.25f;
        proto.cylinder_half_length = 0.5f;
    }
    vector3 point = {0.0f, 0.0f, 0.0f};
    vector3 normal = {0.0f, 0.0f, 0.0f};
    const int picked = cw_pick (px, py, NULL, &point, &normal);
    vector3 center;
    if (picked >= 0) {
        const float ext = cw_extent_along (&proto, normal);
        center = vector3_addition (point, vector3_scaling (normal, ext));
    } else {
        const vector3 floor_point = {0.0f, 0.0f, 0.0f};
        const vector3 floor_normal = {0.0f, 1.0f, 0.0f};
        vector3 hit = {0.0f, 0.0f, 0.0f};
        if (cad_view_ray_plane (ray, floor_point, floor_normal, &hit)) {
            center = hit;
        } else {
            center = vector3_addition (
                ray.origin, vector3_scaling (ray.direction, CW_PLACE_REACH));
        }
    }
    const float rest = cw_down_extent (&proto);
    if (center.y < rest) { center.y = rest; }
    int rc = cad_bad_type;
    if (cw_place_void) {
        if (base == mig_part_sphere) {
            rc = cad_add_void_sphere (&cw_design, proto.radius, center);
        } else if (base == mig_part_cube) {
            rc = cad_add_void_cube (&cw_design, proto.half_extensions, center);
        } else {
            rc = cad_add_void_cylinder (&cw_design, proto.radius,
                                        proto.cylinder_half_length, center);
        }
    } else if (base == mig_part_sphere) {
        rc = cad_add_sphere (&cw_design, proto.radius, center);
    } else if (base == mig_part_cube) {
        rc = cad_add_cube (&cw_design, proto.half_extensions, center);
    } else {
        rc = cad_add_cylinder (&cw_design, proto.radius,
                               proto.cylinder_half_length, center);
    }
    if (rc != cad_ok) {
        char buf [128];
        snprintf (buf, sizeof (buf), "place refused (%s)", cw_err_name (rc));
        cw_status_err (buf);
        return;
    }
    cad_select (&cw_design, cw_design.count - 1);
    cw_refresh_panels ();
    cw_status_refresh ();
}

/* Arrows: step the SELECTED part's dimension on one axis (the user's
 * axis ruling: right/up/down = x/y/z) by CW_RESIZE_STEP in the
 * current +/- direction (LEFT toggles it, shown in the status).
 * Sphere: every arrow drives the one radius; cube: the matching half
 * extension; cylinder: X is the half length (the axle is LOCAL X),
 * Y/Z the radius. Silent with nothing selected (key repeat would
 * spam); frozen during the settle fall (the mode guard in cw_on_key);
 * works MID-CARRY (the carried part's floor clamp refreshes with the
 * new extent). The floor wins after the resize (the lift is written
 * exact). */
static void cw_resize_selected (int axis) {
    if ((cw_design.selected < 0) || (cw_design.selected >= cw_design.count)) {
        return;
    }
    const int idx = cw_design.selected;
    const mig_part *p = &cw_design.parts [idx];
    int locked = 0;
    if (cad_get_locked (&cw_design, idx, &locked) == cad_ok && locked) {
        cw_status_err ("resize refused (part locked)");
        return;
    }
    /* WP7 7.0b: a void record resizes through its geometry twin's verb
     * (cad_set_dims_* accepts void_* types — the same dim fields carry
     * the void's size). */
    const mig_part_type g = cw_geom_twin (p -> type);
    const float step = CW_RESIZE_STEP * (float) cw_resize_grow;
    int rc = cad_bad_type;
    if (g == mig_part_sphere) {
        rc = cad_set_dims_sphere (&cw_design, idx, p -> radius + step);
    } else if (g == mig_part_cube) {
        vector3 he = p -> half_extensions;
        if (axis == 0) { he.x += step; }
        else if (axis == 1) { he.y += step; }
        else { he.z += step; }
        rc = cad_set_dims_cube (&cw_design, idx, he);
    } else {
        if (axis == 0) {
            rc = cad_set_dims_cylinder (&cw_design, idx, p -> radius,
                                        p -> cylinder_half_length + step);
        } else {
            rc = cad_set_dims_cylinder (&cw_design, idx, p -> radius + step,
                                        p -> cylinder_half_length);
        }
    }
    if (rc != cad_ok) {
        char buf [128];
        snprintf (buf, sizeof (buf), "resize refused (%s)", cw_err_name (rc));
        cw_status_err (buf);
        return;
    }
    if ((cw_mode == CW_MODE_CARRY) && (cw_drag_part == idx)) {
        cw_drag_floor_y = cw_down_extent (&cw_design.parts [idx]);
    } else {
        const mig_part *q = &cw_design.parts [idx];
        const float rest = cw_rest_y_for (idx);
        if (q -> position.y < rest) {
            vector3 pos = q -> position;
            pos.y = rest;
            cw_write_exact (idx, pos);
        }
    }
    cw_refresh_panels ();
    cw_status_refresh ();
}

/* G one-shot: drop the SELECTED part onto the nearest CW_SNAP_STEP
 * grid multiple (the user's snap ruling — free placement stays the
 * default, this is the on-demand snap). The rounding is the MODEL's
 * (cad_set_position snaps with the design's own snap_step): the grid
 * pitch is borrowed for this one write and restored — the design
 * stays free. The floor wins: the snapped pose lifts to rest (the
 * lift is written exact). */
static void cw_snap_selected (void) {
    if ((cw_design.selected < 0) || (cw_design.selected >= cw_design.count)) {
        cw_status_err ("snap: nothing selected");
        return;
    }
    const int idx = cw_design.selected;
    int locked = 0;
    if (cad_get_locked (&cw_design, idx, &locked) == cad_ok && locked) {
        cw_status_err ("snap refused (part locked)");
        return;
    }
    const float saved = cw_design.snap_step;
    cw_design.snap_step = CW_SNAP_STEP;
    cad_set_position (&cw_design, idx, cw_design.parts [idx].position);
    cw_design.snap_step = saved;
    const mig_part *p = &cw_design.parts [idx];
    const float rest = cw_rest_y_for (idx);
    if (p -> position.y < rest) {
        vector3 pos = p -> position;
        pos.y = rest;
        cw_write_exact (idx, pos);
    }
    cw_status_ok ("snapped to the nearest 0.25 m grid point");
    cw_refresh_panels ();
}

/* ---- the engine's control scheme (WP4 4.6j) ----------------------------
 * Pointer lock, mouse-look steering and fly movement, cloned from the
 * engine's own input path (input_control.c + simulation_camera.c +
 * mouse_lock.c) with ZERO engine-core changes: mouse_lock_enable/
 * disable touch no engine state, and this window never sets
 * main_inputs.is_mouse_locked, so the engine's delta poll (gated on
 * that flag) never sees CAD deltas — the 4.6f isolation holds. */

/* The free-look primitive (WP4 4.6n — the user's fix ruling: "make it
 * so that the camera with the mouse pivot is free JUST like the
 * original engine itself"). Rotates the view about the EYE by
 * (d_yaw_deg, d_pitch_deg): the eye is captured BEFORE the yaw/pitch
 * change and the orbit bookkeeping (target = eye + forward*distance)
 * is recomputed AFTER, so the eye itself never moves — a pure LOOK,
 * the engine's own first-person turn. 4.6j instead changed yaw/pitch
 * directly, which swung the eye around a target point pinned on the
 * grid (the reported "view is LOCKED to the grid itself"). Early
 * return when both deltas are zero (a no-op must not perturb the
 * target). Pitch clamps to ±85 AFTER the change (the view-math
 * contract's caller-side clamp, cp > 0 there so cad_view_forward
 * stays normalized by construction). */
static void cw_rotate_view (float d_yaw_deg, float d_pitch_deg) {
    if (d_yaw_deg == 0.0f && d_pitch_deg == 0.0f) { return; }
    const vector3 eye = cad_view_eye (&cw_camera);
    cw_camera.yaw_deg += d_yaw_deg;
    cw_camera.pitch_deg += d_pitch_deg;
    if (cw_camera.pitch_deg > 85.0f) { cw_camera.pitch_deg = 85.0f; }
    if (cw_camera.pitch_deg < -85.0f) { cw_camera.pitch_deg = -85.0f; }
    const vector3 forward = cad_view_forward (&cw_camera);
    cw_camera.target = vector3_addition (
        eye, vector3_scaling (forward, cw_camera.distance));
}

/* Steering applied in the ENGINE'S delta convention (dx right+,
 * dy up+). The struct still carries the orbit fields (target, yaw,
 * pitch, distance — cad_view_math's gated basis), but the BEHAVIOUR
 * is now first-person free look: the rotation routes through
 * cw_rotate_view, which rotates about the eye. cad_view_forward's
 * forward_x = -sin(yaw)*cos(pitch), so yaw_deg+ turns LEFT — mouse-
 * right must turn right, hence the yaw negation; pitch_deg is the
 * EYE's elevation above the target, so looking UP lowers it — the
 * pitch negation. Both flips live HERE and nowhere else (the mouse is
 * the only look — 4.6o removed the IJKL steer). Sensitivity is the
 * engine's own config (camera.steer_sensitivity, default 0.12). */
static void cw_apply_steer (float dx_right, float dy_up) {
    const float s = g_cfg.camera.steer_sensitivity;
    cw_rotate_view (-dx_right * s, -dy_up * s);
}

/* Wayland path: drain the relative-pointer deltas ONCE per tick (the
 * input_control_poll_locked_mouse pattern — the compositor stops
 * wl_pointer.motion while the lock is live, so per-event draining
 * starves). mouse_lock_relative_to_camera is the single source of the
 * sign convention (+x right, +y negated to up). X11 has no relative
 * protocol: steering happens per motion event in cw_on_motion. */
static void cw_look_steer (void) {
    if (!mouse_lock_relative_active ()) { return; }
    double rdx = 0.0;
    double rdy = 0.0;
    if (!mouse_lock_take_relative_delta (&rdx, &rdy)) { return; }
    float sx = 0.0f;
    float sy = 0.0f;
    (void) mouse_lock_relative_to_camera (rdx, rdy, &sx, &sy);
    cw_apply_steer (sx, sy);
}

/* Fly translation: the engine's debug-fly block verbatim
 * (simulation_camera.c) — W/S along the forward, A/D along the side,
 * Space up / Shift down along world Y — at move_speed x0.2. The
 * scale is the one deliberate deviation, documented: the engine's
 * 25 m/s default is tuned for its 500 m arena and crosses this ~10 m
 * scene in half a second; 5 m/s flies it like the engine flies its
 * world. Moving the TARGET moves the eye with it (the eye is
 * target - forward*distance), so this IS first-person flight. */
static void cw_fly_translate (float dt) {
    const float speed = g_cfg.camera.move_speed * 0.2f * dt;
    const vector3 fwd = cad_view_forward (&cw_camera);
    const vector3 right = cad_view_right (&cw_camera);
    vector3 t = cw_camera.target;
    if (cw_key_w) { t = vector3_addition (t, vector3_scaling (fwd, speed)); }
    if (cw_key_s) { t = vector3_subtraction (t, vector3_scaling (fwd, speed)); }
    if (cw_key_a) { t = vector3_subtraction (t, vector3_scaling (right, speed)); }
    if (cw_key_d) { t = vector3_addition (t, vector3_scaling (right, speed)); }
    if (cw_key_up) { t.y += speed; }
    if (cw_key_down) { t.y -= speed; }
    cw_camera.target = t;
}

/* Kill every MOVE latch — the fly keys (WP4 4.6p: IJKL is per-press
 * axis motion like the arrows and carries NO latches). Called on lock
 * edges, focus loss and destroy, so a held key never outlives its
 * context. */
static void cw_kill_move_latches (void) {
    cw_key_w = 0;
    cw_key_a = 0;
    cw_key_s = 0;
    cw_key_d = 0;
    cw_key_up = 0;
    cw_key_down = 0;
}

/* Acquire the pointer lock (the engine's re-engage). Dead latches are
 * cleared on BOTH edges so a key held across a lock edge never flies
 * the camera uninvited. */
static void cw_look_lock (void) {
    if (cw_look_locked || !cw_gl_area) { return; }
    mouse_lock_enable (cw_gl_area);
    cw_look_locked = 1;
    cw_kill_move_latches ();
    cw_status_refresh ();
}

static void cw_look_unlock (void) {
    if (!cw_look_locked) { return; }
    cw_look_locked = 0;
    if (cw_gl_area && GTK_IS_WIDGET (cw_gl_area)) {
        mouse_lock_disable (cw_gl_area);
    }
    cw_kill_move_latches ();
    cw_status_refresh ();
}

/* Crosshair grab — the drag_weld_press port with the ray pinned to
 * the screen center: the pick IS the selector (miss clears the
 * selection — the selector's own contract), then grab at the hit
 * depth and carry on the crosshair ray. Only valid while locked (the
 * crosshair exists then). */
static void cw_crosshair_grab (void) {
    if (cw_mode == CW_MODE_CARRY) { return; } /* second press while held: ignore (drag_weld's guard) */
    int w = 0;
    int h = 0;
    if (!cw_widget_pixels (&w, &h)) { return; }
    float t = 0.0f;
    vector3 point = {0.0f, 0.0f, 0.0f};
    const int picked = cw_pick ((double) w * 0.5, (double) h * 0.5, &t, &point,
                                NULL);
    if (picked < 0) {
        cad_select (&cw_design, -1);
        cw_refresh_panels ();
        cw_status_refresh ();
        return;
    }
    int locked = 0;
    if (cad_get_locked (&cw_design, picked, &locked) == cad_ok && locked) {
        cw_status_err ("grab refused (part locked: unlock it in the feature tree)");
        return;
    }
    cad_select (&cw_design, picked);
    cw_drag_part = picked;
    cw_drag_t = t;
    cw_drag_floor_y = cw_down_extent (&cw_design.parts [picked]);
    cw_drag_offset = vector3_subtraction (cw_design.parts [picked].position, point);
    cw_mode = CW_MODE_CARRY;
    cw_refresh_panels ();
    cw_status_refresh ();
}

/* Fit is camera-only navigation: it frames the authored bounds with the
 * gated view math and never writes a design field. The AABB itself comes
 * from the model's oriented-extent measurement, so a rotated part cannot
 * be clipped by a local-dims guess. */
static void cw_fit_view (void) {
    vector3 lo, hi;
    const int rc = cad_measure_bounds (&cw_design, &lo, &hi);
    if (rc != cad_ok) {
        cw_status_err ("fit refused");
        return;
    }
    cw_camera = cad_view_fit_bounds (cw_camera, lo, hi, 1.25f);
    cw_status_ok ("fit view to design bounds");
    event_log_push (log_info, "CAD view: fit to bounds");
}

/* ---- input handlers ---------------------------------------------------- */

static void cw_on_press (GtkGestureClick *gesture, gint n_press, gdouble x,
                         gdouble y, gpointer user_data) {
    (void) n_press;
    (void) user_data;
    /* A click into the viewport leaves the typing block: focus moves
     * to the viewport and the CAD keybinds come back (GTK's own
     * click-to-focus does the same via focusable; this is the
     * deterministic guarantee). */
    gtk_widget_grab_focus (cw_gl_area);
    const guint button = gtk_gesture_single_get_current_button (
        GTK_GESTURE_SINGLE (gesture));
    const GdkModifierType state = gtk_event_controller_get_current_event_state (
        GTK_EVENT_CONTROLLER (gesture));
    cw_last_x = x;
    cw_last_y = y;
    cw_cursor_x = x;
    cw_cursor_y = y;
    /* Any press cancels an active settle: a falling part is snapped to
     * its rest instantly (a part frozen mid-fall forever would be a
     * leak). */
    if (cw_settle_part >= 0) { cw_settle_finish (); }
    /* RMB (button 3): PLACE the picker shape at the aim point — the
     * crosshair while locked, the cursor ray while unlocked (the
     * no-op-mid-carry rule lives in cw_place_part). */
    if (button == 3) {
        if (cw_look_locked) {
            int w = 0;
            int h = 0;
            if (cw_widget_pixels (&w, &h)) {
                cw_place_part ((double) w * 0.5, (double) h * 0.5);
            }
        } else {
            cw_place_part (x, y);
        }
        return;
    }
    /* MMB (button 2): a clean click DESTROYS as before; a DRAG pans the
     * camera (the CAD convention). The destroy is deferred to release so
     * a pan gesture never deletes a part. Pan is viewport-only state. */
    if (button == 2) {
        if (cw_look_locked) {
            cw_crosshair_delete ();
            return;
        }
        cw_panning = 1;
        cw_nav_moved = 0;
        cw_nav_start_x = cw_nav_last_x = x;
        cw_nav_start_y = cw_nav_last_y = y;
        return;
    }
    if (button != 1) { return; }
    if (!cw_look_locked && (state & GDK_ALT_MASK)) {
        /* Alt+LMB: orbit about the model target, NOT the first-person
         * eye-only look. Both are available: the engine look stays on
         * plain pointer-lock, this is the CAD inspection gesture. */
        cw_orbiting = 1;
        cw_nav_start_x = cw_nav_last_x = x;
        cw_nav_start_y = cw_nav_last_y = y;
        return;
    }
    if (!cw_look_locked && (state & (GDK_CONTROL_MASK | GDK_SHIFT_MASK))) {
        /* Unlocked modifier-click = explicit multi-select in the
         * viewport (the feature tree offers the same verbs). Ctrl
         * toggles a member; Shift adds one. No pointer lock, no carry. */
        const int picked = cw_pick (x, y, NULL, NULL, NULL);
        if (picked >= 0) {
            const int rc = (state & GDK_CONTROL_MASK)
                ? cad_select_toggle (&cw_design, picked)
                : cad_select_add (&cw_design, picked);
            if (rc == cad_ok) {
                char buf [96];
                snprintf (buf, sizeof (buf), "selected part %d (multi)", picked);
                cw_status_ok (buf);
            }
        } else if (!(state & GDK_CONTROL_MASK)) {
            (void) cad_select_clear (&cw_design);
        }
        cw_refresh_panels ();
        return;
    }
    if (cw_look_locked) {
        /* LOCKED LMB: the engine's grab under the crosshair
         * (drag_weld_press: pick selects, miss clears, grab at the
         * hit depth; release runs the drop rule). */
        cw_crosshair_grab ();
        return;
    }
    /* UNLOCKED LMB: the engine's re-engage — the click ACQUIRES the
     * pointer lock and nothing else (the S4b rule: the click that
     * acquires the lock must not also grab). The next LMB, now
     * crosshair-aimed, grabs. */
    cw_look_lock ();
}

static void cw_on_release (GtkGestureClick *gesture, gint n_press, gdouble x,
                           gdouble y, gpointer user_data) {
    (void) gesture;
    (void) n_press;
    (void) x;
    (void) y;
    (void) user_data;
    /* A nav gesture owns its button until release; a MMB press that
     * never moved is still the old destroy verb. */
    if (cw_panning) {
        if (!cw_nav_moved) { cw_delete_selected (); }
        cw_panning = 0;
        return;
    }
    if (cw_orbiting) { cw_orbiting = 0; return; }
    /* WP4 4.6i: a released CARRY goes through the drop rule (the S4c
     * port — joined at the touch stays, free space falls to rest). */
    if (cw_mode == CW_MODE_CARRY) {
        cw_release_carry ();
        cw_refresh_panels (); /* one rebuild after the drop, not per frame */
        return;
    }
    cw_mode = CW_MODE_IDLE;
    cw_drag_part = -1;
}

static void cw_on_motion (GtkEventControllerMotion *controller, gdouble x,
                          gdouble y, gpointer user_data) {
    (void) controller;
    (void) user_data;
    const float dx = (float) (x - cw_last_x);
    const float dy = (float) (y - cw_last_y);
    cw_last_x = x;
    cw_last_y = y;
    cw_cursor_x = x;
    cw_cursor_y = y;
    if (cw_orbiting) {
        const float d_x = (float) (x - cw_nav_last_x);
        const float d_y = (float) (y - cw_nav_last_y);
        cw_nav_last_x = x;
        cw_nav_last_y = y;
        if (fabsf ((float) (x - cw_nav_start_x)) > 3.0f ||
            fabsf ((float) (y - cw_nav_start_y)) > 3.0f) {
            cw_nav_moved = 1;
        }
        cw_camera = cad_view_orbit (cw_camera, -d_x * 0.35f, -d_y * 0.35f);
        return;
    }
    if (cw_panning) {
        int w = 0;
        int h = 0;
        const float d_x = (float) (x - cw_nav_last_x);
        const float d_y = (float) (y - cw_nav_last_y);
        cw_nav_last_x = x;
        cw_nav_last_y = y;
        if (fabsf ((float) (x - cw_nav_start_x)) > 3.0f ||
            fabsf ((float) (y - cw_nav_start_y)) > 3.0f) {
            cw_nav_moved = 1;
        }
        if (cw_widget_pixels (&w, &h) && w > 0 && h > 0) {
            cw_camera = cad_view_pan_ndc (cw_camera,
                                          2.0f * d_x / (float) w,
                                          -2.0f * d_y / (float) h);
        }
        return;
    }
    if (cw_look_locked) {
        /* The pointer is the camera now. With a live relative-pointer
         * lock the absolute coordinates are meaningless (the engine's
         * contract: ignore them entirely) — the tick drains the
         * relative deltas. Without one (X11, or a compositor without
         * the protocol): steer from the absolute deltas and re-centre
         * the warped cursor, the engine's on_mouse_movements pattern
         * (deltas clamped to half the surface like there). */
        if (!mouse_lock_relative_active ()) {
            int w = 0;
            int h = 0;
            float cdx = dx;
            float cdy = dy;
            if (cw_widget_pixels (&w, &h)) {
                if (cdx > (float) w / 2.0f) { cdx = (float) w / 2.0f; }
                if (cdx < (float) -w / 2.0f) { cdx = (float) -w / 2.0f; }
                if (cdy > (float) h / 2.0f) { cdy = (float) h / 2.0f; }
                if (cdy < (float) -h / 2.0f) { cdy = (float) -h / 2.0f; }
            }
            cw_apply_steer (cdx, -cdy);
            mouse_lock_reset_centre (cw_gl_area);
        }
        return;
    }
    if (cw_mode == CW_MODE_CARRY) {
        /* The engine carry, recomputed for this motion AND again in
         * the tick every frame (the drag_weld_tick analog): no jump at
         * grab, full 3D. */
        cw_carry_update (x, y);
    }
}

static void cw_on_scroll (GtkEventControllerScroll *controller, gdouble dx,
                          gdouble dy, gpointer user_data) {
    (void) controller;
    (void) dx;
    (void) user_data;
    if (dy == 0.0) { return; } /* horizontal scroll is not a zoom */
    /* Scroll down = zoom out. */
    const float factor = (dy > 0.0) ? 1.1f : (1.0f / 1.1f);
    cw_camera.distance *= factor;
    if (cw_camera.distance < 1.5f) { cw_camera.distance = 1.5f; }
    if (cw_camera.distance > 80.0f) { cw_camera.distance = 80.0f; }
}

/* Typing-block guard: TRUE while keyboard focus is inside the name
 * entry — which in GTK4 means the entry's INTERNAL GtkText leaf, not
 * the GtkEntry itself (gtk_window_get_focus returns the deep focus
 * leaf, so an equality check against the entry never fires — the 4.6g
 * keybinds-while-typed fix). */
static gboolean cw_focus_in_name_entry (void) {
    if (!cw_window || !cw_name_entry) { return FALSE; }
    GtkWidget *focus = gtk_window_get_focus (GTK_WINDOW (cw_window));
    return focus && ((focus == cw_name_entry) ||
                     gtk_widget_is_ancestor (focus, cw_name_entry));
}

/* CAD keys skip the name entry (typing "4sphere2" must not spawn
 * spheres): while the typing block holds focus, only Esc is handled
 * here and everything else propagates to the entry. Outside it —
 * viewport, buttons, dropdown, nothing focused — keybinds work as
 * normal. */
static gboolean cw_on_key (GtkEventControllerKey *controller, guint keyval,
                           guint keycode, GdkModifierType state,
                           gpointer user_data) {
    (void) controller;
    (void) keycode;
    (void) state;
    (void) user_data;
    if (keyval == GDK_KEY_Escape) {
        /* Two-stage, the engine's own convention: locked Esc FREES the
         * pointer (the engine's Esc rule); unlocked Esc closes the
         * window (the 4.6c ruling — and while typing only Esc still
         * works, the 4.6g ruling). */
        if (cw_look_locked) {
            cw_look_unlock ();
            return TRUE;
        }
        if (cw_window) { gtk_window_destroy (GTK_WINDOW (cw_window)); }
        return TRUE;
    }
    if (cw_focus_in_name_entry ()) {
        return FALSE;
    }
    /* The MOVE latches — the FLY keys only (WP4 4.6p: IJKL is
     * per-press axis motion like the arrows, event-driven below in
     * the arrows' settle-guarded switch; it carries no latches).
     * Press sets, the tick polls, release clears (key repeat
     * irrelevant — the engine's on_keypress pattern). The fly only
     * runs while locked (the tick gates it) — a latch set unlocked is
     * simply dead. */
    switch (keyval) {
        case GDK_KEY_w: case GDK_KEY_W: cw_key_w = 1; return TRUE;
        case GDK_KEY_a: case GDK_KEY_A: cw_key_a = 1; return TRUE;
        case GDK_KEY_s: case GDK_KEY_S: cw_key_s = 1; return TRUE;
        case GDK_KEY_d: case GDK_KEY_D: cw_key_d = 1; return TRUE;
        case GDK_KEY_space: cw_key_up = 1; return TRUE;
        case GDK_KEY_Shift_L:
        case GDK_KEY_Shift_R: cw_key_down = 1; return TRUE;
        default: break;
    }
    /* 1/2/3 PICK the shape RMB places (the user's "keep 1/2/3 as
     * pickers" ruling — they no longer add parts directly). Key 8 cycles
     * the same place-type menu the main engine's spawn gun uses
     * (sphere -> cube -> cylinder -> ...); key 9 toggles solid vs void
     * placement (WP7 7.0b — a void is a subtractive record). Keys 4/5/6
     * are the dedicated void pickers (WP7 7.0c): they set the solid type
     * and flip placement to void mode in one press. */
    switch (keyval) {
        case GDK_KEY_1: cw_place_type = mig_part_sphere;
                        cw_status_refresh (); return TRUE;
        case GDK_KEY_2: cw_place_type = mig_part_cube;
                        cw_status_refresh (); return TRUE;
        case GDK_KEY_3: cw_place_type = mig_part_cylinder;
                        cw_status_refresh (); return TRUE;
        case GDK_KEY_4: cw_place_type = mig_part_sphere;
                        cw_place_void = 1;
                        cw_status_refresh (); return TRUE; /* void sphere */
        case GDK_KEY_5: cw_place_type = mig_part_cube;
                        cw_place_void = 1;
                        cw_status_refresh (); return TRUE; /* void cube */
        case GDK_KEY_6: cw_place_type = mig_part_cylinder;
                        cw_place_void = 1;
                        cw_status_refresh (); return TRUE; /* void cylinder */
        case GDK_KEY_8: cw_place_type = (cw_place_type + 1) % 3;
                        cw_status_refresh (); return TRUE; /* menu: next type */
        case GDK_KEY_9: cw_place_void = !cw_place_void;
                        cw_status_refresh (); return TRUE; /* solid <-> void */
        default: break;
    }
    /* Arrows resize the SELECTED part (the user's axis ruling:
     * right/up/down = x/y/z, LEFT toggles the +/- direction, shown in
     * the status) AND IJKL moves it — the arrows' motion twin (WP4
     * 4.6p: I = x, K = y, L = z, J = the +/- toggle, "mov +/-").
     * Frozen during the settle fall (the mode guard — a resize or
     * nudge under the fall would fight the settle's own writes);
     * silent with nothing selected and not carrying. */
    if (cw_mode != CW_MODE_SETTLING) {
        switch (keyval) {
            case GDK_KEY_Right: cw_resize_selected (0); return TRUE;
            case GDK_KEY_Up: cw_resize_selected (1); return TRUE;
            case GDK_KEY_Down: cw_resize_selected (2); return TRUE;
            case GDK_KEY_Left:
                cw_resize_grow = -cw_resize_grow;
                cw_status_refresh ();
                return TRUE;
            case GDK_KEY_i: case GDK_KEY_I: cw_nudge_axis (0); return TRUE;
            case GDK_KEY_k: case GDK_KEY_K: cw_nudge_axis (1); return TRUE;
            case GDK_KEY_l: case GDK_KEY_L: cw_nudge_axis (2); return TRUE;
            case GDK_KEY_j: case GDK_KEY_J:
                cw_nudge_dir = -cw_nudge_dir;
                cw_status_refresh ();
                return TRUE;
            default: break;
        }
    }
    /* G one-shot: snap the SELECTED part to the nearest 0.25 m grid
     * point (the user's "free placement, BUT with a keybind when a
     * object is selected to place it in the nearest snap" — the
     * G-as-toggle is purged). IDLE only: a carry or a settle owns the
     * part's pose until it ends. */
    if (cw_mode == CW_MODE_IDLE) {
        if ((keyval == GDK_KEY_g) || (keyval == GDK_KEY_G)) {
            cw_snap_selected ();
            return TRUE;
        }
        /* WP7 7.0c: one-shot undo of the most recent destructive
         * subtract (cad_undo restores the pre-subtract snapshot). IDLE
         * only — a carry or a settle owns the part's pose. */
        if ((keyval == GDK_KEY_u) || (keyval == GDK_KEY_U)) {
            int rc = cad_undo (&cw_design);
            if (rc == cad_ok) {
                cw_status_ok ("undo: last edit reverted");
                cw_refresh_panels ();
            } else {
                cw_status_err ("undo: nothing to revert");
            }
            cw_status_refresh ();
            return TRUE;
        }
    }
    return FALSE;
}

/* The engine's on_key_released pattern (input_control.c): a latch set
 * on press dies on release — polled latches make key repeat irrelevant
 * and a key held across a lock/unlock edge dies with the latches
 * (cw_kill_move_latches). Returns FALSE so releases keep propagating. */
static gboolean cw_on_key_release (GtkEventControllerKey *controller,
                                   guint keyval, guint keycode,
                                   GdkModifierType state, gpointer user_data) {
    (void) controller;
    (void) keycode;
    (void) state;
    (void) user_data;
    switch (keyval) {
        case GDK_KEY_w: case GDK_KEY_W: cw_key_w = 0; break;
        case GDK_KEY_a: case GDK_KEY_A: cw_key_a = 0; break;
        case GDK_KEY_s: case GDK_KEY_S: cw_key_s = 0; break;
        case GDK_KEY_d: case GDK_KEY_D: cw_key_d = 0; break;
        case GDK_KEY_space: cw_key_up = 0; break;
        case GDK_KEY_Shift_L:
        case GDK_KEY_Shift_R: cw_key_down = 0; break;
        default: break;
    }
    return FALSE;
}

/* ---- GL callbacks ------------------------------------------------------ */

static void cw_on_realize (GtkGLArea *area, gpointer user_data) {
    (void) user_data;
    if (gtk_gl_area_get_error (area) != NULL) {
        printf ("[cad] gl area error: %s\n", gtk_gl_area_get_error (area) -> message);
        return;
    }
    gtk_gl_area_make_current (area);
    glEnable (GL_DEPTH_TEST);
    cw_program = cw_build_program ();
    if (cw_program == 0) { return; }
    cw_u_viewproj = glGetUniformLocation (cw_program, "u_viewproj");
    cw_u_model = glGetUniformLocation (cw_program, "u_model");
    cw_u_inv_scale = glGetUniformLocation (cw_program, "u_inv_scale");
    cw_u_color = glGetUniformLocation (cw_program, "u_color");
    cw_u_selected = glGetUniformLocation (cw_program, "u_selected");
    cw_u_unlit = glGetUniformLocation (cw_program, "u_unlit");
    cw_count_sphere = cw_fill_sphere (cw_mesh_sphere);
    cw_count_cube = cw_fill_cube (cw_mesh_cube);
    cw_count_cylinder = cw_fill_cylinder (cw_mesh_cylinder);
    cw_count_grid = cw_fill_grid (cw_mesh_grid);
    cw_count_crosshair = cw_fill_crosshair (cw_mesh_crosshair);
    cw_count_axes = cw_fill_axes (cw_mesh_axes);
    cw_make_vao (cw_mesh_sphere, CW_SPHERE_FLOATS, &cw_vao_sphere,
                 &cw_vbo_sphere, &cw_count_sphere);
    cw_make_vao (cw_mesh_cube, CW_CUBE_FLOATS, &cw_vao_cube, &cw_vbo_cube,
                 &cw_count_cube);
    cw_make_vao (cw_mesh_cylinder, CW_CYLINDER_FLOATS, &cw_vao_cylinder,
                 &cw_vbo_cylinder, &cw_count_cylinder);
    cw_make_vao (cw_mesh_grid, CW_GRID_FLOATS, &cw_vao_grid, &cw_vbo_grid,
                 &cw_count_grid);
    cw_make_vao (cw_mesh_crosshair, CW_CROSSHAIR_FLOATS, &cw_vao_crosshair,
                 &cw_vbo_crosshair, &cw_count_crosshair);
    cw_make_vao (cw_mesh_axes, CW_AXES_FLOATS, &cw_vao_axes, &cw_vbo_axes,
                 &cw_count_axes);
}

static void cw_gl_release (void) {
    if (!cw_gl_area || !GTK_IS_WIDGET (cw_gl_area)) { return; }
    if (gtk_widget_get_realized (cw_gl_area)) {
        gtk_gl_area_make_current (GTK_GL_AREA (cw_gl_area));
        if (gtk_gl_area_get_error (GTK_GL_AREA (cw_gl_area)) == NULL) {
            if (cw_program) { glDeleteProgram (cw_program); }
            const GLuint vaos [6] = {cw_vao_sphere, cw_vao_cube,
                                     cw_vao_cylinder, cw_vao_grid,
                                     cw_vao_crosshair, cw_vao_axes};
            const GLuint vbos [6] = {cw_vbo_sphere, cw_vbo_cube,
                                     cw_vbo_cylinder, cw_vbo_grid,
                                     cw_vbo_crosshair, cw_vbo_axes};
            glDeleteVertexArrays (6, vaos);
            glDeleteBuffers (6, vbos);
        }
    }
    cw_program = 0;
    cw_vao_sphere = 0; cw_vbo_sphere = 0; cw_count_sphere = 0;
    cw_vao_cube = 0; cw_vbo_cube = 0; cw_count_cube = 0;
    cw_vao_cylinder = 0; cw_vbo_cylinder = 0; cw_count_cylinder = 0;
    cw_vao_grid = 0; cw_vbo_grid = 0; cw_count_grid = 0;
    cw_vao_crosshair = 0; cw_vbo_crosshair = 0; cw_count_crosshair = 0;
    cw_vao_axes = 0; cw_vbo_axes = 0; cw_count_axes = 0;
}

/* Authored per-part colour is the truth; the type palette is only the
 * default look for the neutral (0.5,0.5,0.5) value the grammar stamps on
 * a fresh part. Voids keep their dimmed tint so absence still reads as
 * absence. */
static void cw_part_color (const mig_part *p, int index, float out [3]) {
    vector3 authored = {0.5f, 0.5f, 0.5f};
    if (cad_get_part_color (&cw_design, index, &authored) != cad_ok) {
        authored = (vector3) {0.5f, 0.5f, 0.5f};
    }
    const int neutral = fabsf (authored.x - 0.5f) < 1e-3f &&
                        fabsf (authored.y - 0.5f) < 1e-3f &&
                        fabsf (authored.z - 0.5f) < 1e-3f;
    if (neutral) {
        const mig_part_type g = cw_geom_twin (p -> type);
        if (g == mig_part_sphere) {
            out [0] = 0.36f; out [1] = 0.55f; out [2] = 0.90f;
        } else if (g == mig_part_cube) {
            out [0] = 0.40f; out [1] = 0.72f; out [2] = 0.45f;
        } else {
            out [0] = 0.90f; out [1] = 0.60f; out [2] = 0.30f;
        }
    } else {
        out [0] = authored.x; out [1] = authored.y; out [2] = authored.z;
    }
    if (p -> type >= mig_part_void_sphere) {
        out [0] *= 0.45f; out [1] *= 0.45f; out [2] *= 0.45f;
    }
}

static gboolean cw_on_render (GtkGLArea *area, GdkGLContext *context,
                              gpointer user_data) {
    (void) area;
    (void) context;
    (void) user_data;
    int w = 0;
    int h = 0;
    if (!cw_widget_pixels (&w, &h)) { return TRUE; }
    if (cw_program == 0) { return TRUE; }
    glViewport (0, 0, (GLint) w, (GLint) h);
    glClearColor (0.12f, 0.13f, 0.16f, 1.0f);
    glClear (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    cw_camera.aspect = (float) w / (float) h;
    cw_mat4 view;
    cw_mat4 proj;
    cw_mat4 vp;
    cw_mat_look_at (view, &cw_camera);
    int ortho = 0;
    (void) cad_get_ortho (&cw_design, &ortho);
    if (ortho) {
        const float half_h = cw_camera.distance * tanf (
            cw_camera.fov_y_deg * (float) MATH_PI / 360.0f);
        cw_mat_orthographic (proj, half_h, cw_camera.aspect, 0.05f, 200.0f);
    } else {
        cw_mat_perspective (proj, cw_camera.fov_y_deg, cw_camera.aspect,
                            0.05f, 200.0f);
    }
    cw_mat_multiply (vp, proj, view);
    glUseProgram (cw_program);
    glUniformMatrix4fv (cw_u_viewproj, 1, GL_FALSE, vp);
    /* the grid: unlit, identity model */
    cw_mat4 identity;
    cw_mat_identity (identity);
    const float grid_inv [3] = {1.0f, 1.0f, 1.0f};
    const float grid_col [3] = {0.34f, 0.37f, 0.42f};
    glUniformMatrix4fv (cw_u_model, 1, GL_FALSE, identity);
    glUniform3fv (cw_u_inv_scale, 1, grid_inv);
    glUniform3fv (cw_u_color, 1, grid_col);
    glUniform1f (cw_u_selected, 0.0f);
    glUniform1f (cw_u_unlit, 1.0f);
    if (cw_show_grid) {
        glBindVertexArray (cw_vao_grid);
        glDrawArrays (GL_LINES, 0, (GLint) cw_count_grid);
        /* World axes: X red, Y green, Z blue. Three 2-vertex draws from
         * one VAO — the origin marker that makes standard views legible. */
        glBindVertexArray (cw_vao_axes);
        const float axis_colors [3][3] = {{0.85f, 0.30f, 0.30f},
                                          {0.30f, 0.80f, 0.40f},
                                          {0.35f, 0.50f, 0.95f}};
        for (int axis = 0; axis < 3; axis++) {
            glUniform3fv (cw_u_color, 1, axis_colors [axis]);
            glDrawArrays (GL_LINES, axis * 2, 2);
        }
    }
    /* the parts */
    glUniform1f (cw_u_unlit, 0.0f);
    for (int i = 0; i < cw_design.count; i++) {
        const mig_part *p = &cw_design.parts [i];
        int visible = 1;
        if (cad_get_visible (&cw_design, i, &visible) != cad_ok || !visible) {
            continue; /* editor-only hide: still in the model, not in the view */
        }
        /* WP7 7.0b: a void record shares its twin's geometry — draw the
         * twin mesh/scale but dim the color so a cavity reads as
         * absence, never as material. */
        const mig_part_type g = cw_geom_twin (p -> type);
        vector3 scale = {1.0f, 1.0f, 1.0f};
        float color [3] = {0.5f, 0.5f, 0.5f};
        cw_part_color (p, i, color);
        GLuint vao = cw_vao_sphere;
        int count = cw_count_sphere;
        if (g == mig_part_sphere) {
            scale = (vector3) {p -> radius, p -> radius, p -> radius};
            vao = cw_vao_sphere;
            count = cw_count_sphere;
        } else if (g == mig_part_cube) {
            scale = p -> half_extensions;
            vao = cw_vao_cube;
            count = cw_count_cube;
        } else {
            /* axle LOCAL X: X extent = half length, Y/Z = radius */
            scale = (vector3) {p -> cylinder_half_length, p -> radius, p -> radius};
            vao = cw_vao_cylinder;
            count = cw_count_cylinder;
        }
        const vector3 inv_scale = {1.0f / scale.x, 1.0f / scale.y, 1.0f / scale.z};
        cw_mat4 model;
        cw_mat_model (model, p -> position, p -> orientation, scale);
        glUniformMatrix4fv (cw_u_model, 1, GL_FALSE, model);
        glUniform3fv (cw_u_inv_scale, 1, &inv_scale.x);
        glUniform3fv (cw_u_color, 1, color);
        glUniform1f (cw_u_selected,
                     (i == cw_design.selected ||
                      cad_selection_contains (&cw_design, i)) ? 1.0f : 0.0f);
        glBindVertexArray (vao);
        glDrawArrays (GL_TRIANGLES, 0, (GLint) count);
    }
    /* WP4 4.6j: the CROSSHAIR while the pointer is locked — the cursor
     * is gone, so the aim point must be drawn. Identity viewproj +
     * model pass the NDC lines straight through (always the exact
     * screen center), depth test off so it reads over anything. */
    if (cw_look_locked) {
        glDisable (GL_DEPTH_TEST);
        glUniformMatrix4fv (cw_u_viewproj, 1, GL_FALSE, identity);
        glUniformMatrix4fv (cw_u_model, 1, GL_FALSE, identity);
        glUniform3fv (cw_u_inv_scale, 1, grid_inv);
        const float cross_col [3] = {0.85f, 0.90f, 0.98f};
        glUniform3fv (cw_u_color, 1, cross_col);
        glUniform1f (cw_u_selected, 0.0f);
        glUniform1f (cw_u_unlit, 1.0f);
        glBindVertexArray (cw_vao_crosshair);
        glDrawArrays (GL_LINES, 0, (GLint) cw_count_crosshair);
        glEnable (GL_DEPTH_TEST);
    }
    glBindVertexArray (0);
    return TRUE;
}

static gboolean cw_tick (gpointer user_data) {
    (void) user_data;
    /* The window's frame loop (16 ms) now runs the ENGINE control
     * scheme (4.6j) AND the 4.6i interaction follow:
     *   - steering: the Wayland relative deltas drain ONCE here (the
     *     input_control_poll_locked_mouse analog; X11 steers per
     *     motion event instead);
     *   - fly: the latched WASD/Space/Shift translate;
     *   - IJKL is NOT polled here (WP4 4.6p: it is the arrows'
     *     motion twin — event-driven per press in cw_on_key, folding
     *     into the carry grip or writing the selected part exact);
     *   - the carried part follows EVERY frame — the crosshair ray
     *     while locked, the stored cursor otherwise (zoom mid-carry
     *     keeps it glued); a settling part falls at the world's own
     *     gravity. dt is the tick period (16 ms). */
    if (cw_look_locked) {
        cw_look_steer ();
        cw_fly_translate (0.016f);
    }
    if (cw_mode == CW_MODE_CARRY) {
        if (cw_look_locked) {
            cw_carry_apply_ndc (0.0f, 0.0f);
        } else {
            cw_carry_update (cw_cursor_x, cw_cursor_y);
        }
    } else if (cw_mode == CW_MODE_SETTLING) {
        cw_settle_tick (0.016f);
    }
    if (cw_gl_area && GTK_IS_WIDGET (cw_gl_area)) {
        gtk_gl_area_queue_render (GTK_GL_AREA (cw_gl_area));
    }
    return G_SOURCE_CONTINUE;
}

/* One-shot after present: the window opens VIEWPORT-focused so the CAD
 * keybinds work immediately (the name entry is opt-in by click or
 * Tab). The idle runs after the map, so the grab lands instead of
 * racing GTK's first-focusable-child assignment — the entry is first
 * in the box and would otherwise own the keys on open. */
static gboolean cw_focus_viewport_idle (gpointer user_data) {
    (void) user_data;
    if (cw_gl_area && GTK_IS_WIDGET (cw_gl_area)) {
        gtk_widget_grab_focus (cw_gl_area);
    }
    return G_SOURCE_REMOVE;
}

static void cw_on_destroy (GtkWidget *widget, gpointer user_data) {
    (void) widget;
    (void) user_data;
    /* WP4 4.6j: free the pointer FIRST — the lock is live GL/GDK
     * state tied to this window's surface and the handlers below
     * null it. */
    cw_look_unlock ();
    cad_menus_set_level (0); /* no menu may outlive its owning window */
    if (cw_timeout_id) {
        g_source_remove (cw_timeout_id);
        cw_timeout_id = 0;
    }
    cw_gl_release ();
    cw_window = NULL;
    cw_gl_area = NULL;
    cw_name_entry = NULL;
    cw_spec_dropdown = NULL;
    cw_status_label = NULL;
    cw_tree = NULL;
    cw_prop_title = NULL; cw_prop_detail = NULL;
    cw_prop_pos [0] = NULL; cw_prop_pos [1] = NULL; cw_prop_pos [2] = NULL;
    cw_prop_dims = NULL; cw_prop_mass = NULL; cw_prop_name = NULL;
    cw_prop_color = NULL; cw_prop_visible = NULL; cw_prop_locked = NULL;
    cw_grid_check = NULL;
    cw_mode = CW_MODE_IDLE;
    cw_drag_part = -1;
    /* WP4 4.6i: nothing may survive a close pointing at the design —
     * the settle slot too (the design persists; a stale settle would
     * resume falling on reopen). */
    cw_settle_part = -1;
    cw_settle_v = 0.0f;
    /* WP4 4.6j: the look state dies with the window (idempotent —
     * cw_look_unlock already ran above; this covers a destroy that
     * skipped it). */
    cw_look_locked = 0;
    cw_orbiting = 0; cw_panning = 0; cw_nav_moved = 0;
    cw_kill_move_latches ();
}

/* The engine's on_focus_out analog (root_gtk.c's focus "leave"
 * controller): losing the window frees the pointer and kills the fly
 * latches — a held W must not fly a window the user has already
 * left. */
static void cw_on_focus_leave (GtkEventControllerFocus *ctrl,
                               gpointer user_data) {
    (void) ctrl;
    (void) user_data;
    cw_look_unlock ();
}

static gboolean cw_on_close_request (GtkWidget *widget, gpointer user_data) {
    (void) widget;
    (void) user_data;
    return FALSE; /* let the destroy proceed */
}

static void cw_on_save_clicked (GtkButton *button, gpointer user_data) {
    (void) button;
    (void) user_data;
    cw_save_design ();
}

static void cw_on_load_clicked (GtkButton *button, gpointer user_data) {
    (void) button;
    (void) user_data;
    cw_load_selected ();
}

static void cw_on_spawn_clicked (GtkButton *button, gpointer user_data) {
    (void) button;
    (void) user_data;
    cw_spawn_to_world ();
}

static void cw_on_name_activate (GtkEntry *entry, gpointer user_data) {
    (void) entry;
    (void) user_data;
    cw_rename_from_entry ();
}

/* GUI buttons are thin: every semantic action goes through the headless
 * menu logic, and fit/grid are camera-only navigation helpers. */
static void cw_on_action_button (GtkButton *button, gpointer user_data) {
    (void) button;
    (void) cad_menus_apply_action ((cad_menu_action) GPOINTER_TO_INT (user_data));
}

static void cw_on_fit_clicked (GtkButton *button, gpointer user_data) {
    (void) button;
    (void) user_data;
    cw_fit_view ();
}

static void cw_on_grid_toggle (GtkToggleButton *button, gpointer user_data) {
    (void) user_data;
    cw_show_grid = gtk_toggle_button_get_active (button) ? 1 : 0;
    if (cw_gl_area && GTK_IS_WIDGET (cw_gl_area)) {
        gtk_gl_area_queue_render (GTK_GL_AREA (cw_gl_area));
    }
}

/* ---- the window -------------------------------------------------------- */

void cad_window_toggle (void) {
    if (!cw_design_ready) {
        cad_design_init (&cw_design);
        /* WP4 4.6o: a legal name ALWAYS exists. cad_design_init leaves
         * the name empty and the spec grammar refuses an empty name —
         * every fresh save died with "save refused (bad-name)" (the
         * user's report). "untitled" is store-replace-on-save, so
         * consecutive saves of the same design overwrite cleanly. */
        cad_set_name (&cw_design, "untitled");
        /* A default pose so the first open shows a usable rig: the
         * camera looks at the grid origin from the usual 3/4 angle. */
        cw_camera.target = (vector3) {0.0f, 0.4f, 0.0f};
        cw_camera.yaw_deg = 30.0f;
        cw_camera.pitch_deg = 25.0f;
        cw_camera.distance = 9.0f;
        cw_camera.fov_y_deg = 50.0f;
        cw_camera.aspect = 1.5f;
        /* WP4 4.6m: new designs start FREE (snap 0) — with the
         * G-as-toggle purged, the 4.6h snapped default would quantize
         * every move and IJKL nudge against the user's "free
         * placement, BUT with a keybind ... to place it in the nearest
         * snap" ruling; G is that keybind now. (This supersedes the
         * 4.6h GUI preference; the gated model's own default was
         * always 0.) */
        cw_design.snap_step = 0.0f;
        cw_design_ready = 1;
    }
    if (cw_window) {
        gtk_window_destroy (GTK_WINDOW (cw_window));
        return;
    }
    /* MIG WP4 4.6f: taking over the pointer means the engine's pointer
     * grab must die FIRST. With the relative-pointer lock live, mouse
     * motion over any window — this one included — fed the main camera
     * (the 2-window report), and on X11 the re-centre warp fought the
     * cursor. mouse_lock_disable is idempotent; the main window's
     * focus-out releases it too (the generic fix), this explicit
     * release is the guarantee if focus transfer never happens. The
     * lock re-engages on the next deliberate main-window click. */
    if (main_inputs.is_mouse_locked) {
        main_inputs.is_mouse_locked = false;
        if (g_gl_area && GTK_IS_WIDGET (g_gl_area)) {
            mouse_lock_disable (g_gl_area);
        }
    }
    cw_window = gtk_window_new ();
    gtk_widget_set_name (cw_window, "mpe-cad-window");
    gtk_window_set_default_size (GTK_WINDOW (cw_window), 900, 640);
    gtk_window_set_title (GTK_WINDOW (cw_window), "MPE CAD");
    if (g_gl_area) {
        GtkRoot *toplevel = gtk_widget_get_root (g_gl_area);
        if (toplevel && GTK_IS_WINDOW (toplevel)) {
            gtk_window_set_transient_for (GTK_WINDOW (cw_window),
                                          GTK_WINDOW (toplevel));
        }
    }
    g_signal_connect (cw_window, "destroy", G_CALLBACK (cw_on_destroy), NULL);
    g_signal_connect (cw_window, "close-request",
                      G_CALLBACK (cw_on_close_request), NULL);
    GtkEventController *keys = gtk_event_controller_key_new ();
    gtk_event_controller_set_propagation_phase (keys, GTK_PHASE_CAPTURE);
    gtk_widget_add_controller (cw_window, keys);
    g_signal_connect (keys, "key-pressed", G_CALLBACK (cw_on_key), NULL);
    /* WP4 4.6j: the engine's latch pattern needs the release edge too
     * (root_gtk.c wires the same pair on the main window). */
    g_signal_connect (keys, "key-released", G_CALLBACK (cw_on_key_release),
                      NULL);
    /* The engine's focus-out release (root_gtk.c:118 pattern): losing
     * the window frees the pointer and the fly latches. */
    GtkEventController *focus_ctrl = gtk_event_controller_focus_new ();
    g_signal_connect (focus_ctrl, "leave", G_CALLBACK (cw_on_focus_leave),
                      NULL);
    gtk_widget_add_controller (cw_window, focus_ctrl);

    static bool css_installed = false;
    if (!css_installed) {
        GtkCssProvider *css = gtk_css_provider_new ();
        gtk_css_provider_load_from_string (css,
            "#mpe-cad-window { background: rgba(16,17,22,0.96); }\n"
            "#mpe-cad-window label { color: #e8e8f0; font-size: 12px; }\n"
            "#mpe-cad-window .cad-selected { background: rgba(72,112,190,0.55); }\n");
        gtk_style_context_add_provider_for_display (
            gdk_display_get_default (), GTK_STYLE_PROVIDER (css),
            GTK_STYLE_PROVIDER_PRIORITY_APPLICATION);
        g_object_unref (css);
        css_installed = true;
    }

    /* top bar: name entry + spec dropdown + load/save */
    GtkWidget *bar = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 6);
    gtk_widget_set_margin_top (bar, 8);
    gtk_widget_set_margin_bottom (bar, 8);
    gtk_widget_set_margin_start (bar, 8);
    gtk_widget_set_margin_end (bar, 8);
    GtkWidget *name_label = gtk_label_new ("Name");
    gtk_label_set_xalign (GTK_LABEL (name_label), 0.0f);
    gtk_box_append (GTK_BOX (bar), name_label);
    cw_name_entry = gtk_entry_new ();
    gtk_editable_set_text (GTK_EDITABLE (cw_name_entry), cw_design.name);
    gtk_widget_set_hexpand (cw_name_entry, TRUE);
    g_signal_connect (cw_name_entry, "activate",
                      G_CALLBACK (cw_on_name_activate), NULL);
    gtk_box_append (GTK_BOX (bar), cw_name_entry);
    GtkWidget *load_btn = gtk_button_new_with_label ("Load");
    g_signal_connect (load_btn, "clicked", G_CALLBACK (cw_on_load_clicked), NULL);
    gtk_box_append (GTK_BOX (bar), load_btn);
    GtkWidget *save_btn = gtk_button_new_with_label ("Save");
    gtk_widget_add_css_class (save_btn, "suggested-action");
    g_signal_connect (save_btn, "clicked", G_CALLBACK (cw_on_save_clicked), NULL);
    gtk_box_append (GTK_BOX (bar), save_btn);
    /* WP4 4.6e: the world hookup button (the 4.6m purge removed the P
     * keybind; the button is the only path now). The spawned composite
     * is the design's own body in the shared world — the main viewport
     * shows it exactly where the CAD grid had it. */
    GtkWidget *spawn_btn = gtk_button_new_with_label ("Spawn to world");
    g_signal_connect (spawn_btn, "clicked", G_CALLBACK (cw_on_spawn_clicked),
                      NULL);
    gtk_box_append (GTK_BOX (bar), spawn_btn);
    cw_spec_dropdown = gtk_drop_down_new (NULL, NULL);
    gtk_widget_set_hexpand (cw_spec_dropdown, TRUE);
    gtk_box_append (GTK_BOX (bar), cw_spec_dropdown);

    cw_status_label = gtk_label_new ("MPE CAD");
    gtk_label_set_xalign (GTK_LABEL (cw_status_label), 0.0f);
    gtk_widget_set_margin_start (cw_status_label, 8);
    gtk_widget_set_margin_end (cw_status_label, 8);

    /* Phase 2 workspace: feature tree | viewport | properties. All three
     * panes read the ONE design; none of them owns a copy. */
    GtkWidget *workspace = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 6);
    gtk_widget_set_hexpand (workspace, TRUE);
    gtk_widget_set_vexpand (workspace, TRUE);

    /* LEFT: the feature tree. Ctrl-click toggles a member, Shift-click
     * adds one, plain click selects exclusively — the same model verbs
     * the viewport modifier-clicks use. */
    GtkWidget *left = gtk_box_new (GTK_ORIENTATION_VERTICAL, 4);
    gtk_widget_set_size_request (left, 230, -1);
    GtkWidget *tree_label = gtk_label_new ("Features  (click / Shift+add / Ctrl+toggle)");
    gtk_label_set_xalign (GTK_LABEL (tree_label), 0.0f);
    gtk_box_append (GTK_BOX (left), tree_label);
    cw_tree = gtk_list_box_new ();
    gtk_list_box_set_selection_mode (GTK_LIST_BOX (cw_tree), GTK_SELECTION_NONE);
    GtkWidget *tree_scroll = gtk_scrolled_window_new ();
    gtk_scrolled_window_set_min_content_width (
        GTK_SCROLLED_WINDOW (tree_scroll), 220);
    gtk_scrolled_window_set_child (GTK_SCROLLED_WINDOW (tree_scroll), cw_tree);
    gtk_widget_set_vexpand (tree_scroll, TRUE);
    gtk_box_append (GTK_BOX (left), tree_scroll);

    /* CENTER: navigation toolbar + the GL viewport. */
    GtkWidget *center = gtk_box_new (GTK_ORIENTATION_VERTICAL, 4);
    gtk_widget_set_hexpand (center, TRUE);
    GtkWidget *viewbar = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
    struct { const char *label; cad_menu_action action; } actions [] = {
        {"Fit", CAD_MENU_ACTION_NONE},
        {"ISO", CAD_MENU_VIEW_ISO},
        {"Front", CAD_MENU_VIEW_FRONT},
        {"Top", CAD_MENU_VIEW_TOP},
        {"Right", CAD_MENU_VIEW_RIGHT},
        {"Ortho", CAD_MENU_ORTHO_TOGGLE},
        {"All", CAD_MENU_SEL_ALL},
        {"Clear", CAD_MENU_SEL_CLEAR},
        {"Undo", CAD_MENU_UNDO},
        {"Redo", CAD_MENU_REDO}
    };
    for (guint i = 0; i < G_N_ELEMENTS (actions); i++) {
        GtkWidget *btn = gtk_button_new_with_label (actions [i].label);
        if (i == 0) {
            g_signal_connect (btn, "clicked", G_CALLBACK (cw_on_fit_clicked), NULL);
        } else {
            g_signal_connect (btn, "clicked", G_CALLBACK (cw_on_action_button),
                              GINT_TO_POINTER ((int) actions [i].action));
        }
        gtk_box_append (GTK_BOX (viewbar), btn);
    }
    cw_grid_check = gtk_check_button_new_with_label ("Grid / axes");
    gtk_toggle_button_set_active (GTK_TOGGLE_BUTTON (cw_grid_check),
                                  cw_show_grid != 0);
    g_signal_connect (cw_grid_check, "toggled", G_CALLBACK (cw_on_grid_toggle),
                      NULL);
    gtk_box_append (GTK_BOX (viewbar), cw_grid_check);
    gtk_box_append (GTK_BOX (center), viewbar);

    cw_gl_area = gtk_gl_area_new ();
    gtk_gl_area_set_has_depth_buffer (GTK_GL_AREA (cw_gl_area), TRUE);
    gtk_gl_area_set_allowed_apis (GTK_GL_AREA (cw_gl_area), GDK_GL_API_GL);
    gtk_widget_set_vexpand (cw_gl_area, TRUE);
    /* WP4 4.6g: the viewport is a focus stop, so a click into it
     * returns the keyboard from the typing block (the CAD keybinds
     * follow the focus). */
    gtk_widget_set_focusable (cw_gl_area, TRUE);
    g_signal_connect (cw_gl_area, "realize", G_CALLBACK (cw_on_realize), NULL);
    g_signal_connect (cw_gl_area, "render", G_CALLBACK (cw_on_render), NULL);
    GtkEventController *motion = gtk_event_controller_motion_new ();
    g_signal_connect (motion, "motion", G_CALLBACK (cw_on_motion), NULL);
    gtk_widget_add_controller (cw_gl_area, motion);
    GtkGesture *click = gtk_gesture_click_new ();
    gtk_gesture_single_set_button (GTK_GESTURE_SINGLE (click), 0);
    g_signal_connect (click, "pressed", G_CALLBACK (cw_on_press), NULL);
    g_signal_connect (click, "released", G_CALLBACK (cw_on_release), NULL);
    gtk_widget_add_controller (cw_gl_area, GTK_EVENT_CONTROLLER (click));
    GtkEventController *scroll = gtk_event_controller_scroll_new (
        GTK_EVENT_CONTROLLER_SCROLL_BOTH_AXES);
    g_signal_connect (scroll, "scroll", G_CALLBACK (cw_on_scroll), NULL);
    gtk_widget_add_controller (cw_gl_area, scroll);
    gtk_box_append (GTK_BOX (center), cw_gl_area);

    /* RIGHT: the property inspector. Name, colour and visibility/lock are
     * editable model properties; geometry/analysis are read-only mirrors
     * (the menu verbs own every geometry edit). */
    GtkWidget *right = gtk_box_new (GTK_ORIENTATION_VERTICAL, 4);
    gtk_widget_set_size_request (right, 270, -1);
    cw_prop_title = gtk_label_new ("No part selected");
    gtk_label_set_xalign (GTK_LABEL (cw_prop_title), 0.0f);
    cw_prop_detail = gtk_label_new ("-");
    gtk_label_set_xalign (GTK_LABEL (cw_prop_detail), 0.0f);
    gtk_label_set_wrap (GTK_LABEL (cw_prop_detail), TRUE);
    gtk_box_append (GTK_BOX (right), cw_prop_title);
    gtk_box_append (GTK_BOX (right), cw_prop_detail);
    GtkWidget *sep = gtk_separator_new (GTK_ORIENTATION_HORIZONTAL);
    gtk_box_append (GTK_BOX (right), sep);

    gtk_box_append (GTK_BOX (right), gtk_label_new ("Name tag (Enter to apply)"));
    cw_prop_name = gtk_entry_new ();
    gtk_entry_set_placeholder_text (GTK_ENTRY (cw_prop_name), "part tag");
    g_signal_connect (cw_prop_name, "activate", G_CALLBACK (cw_on_prop_name), NULL);
    gtk_box_append (GTK_BOX (right), cw_prop_name);

    GtkWidget *color_row = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 6);
    gtk_box_append (GTK_BOX (color_row), gtk_label_new ("Colour"));
    GtkColorDialog *color_dialog = gtk_color_dialog_new ();
    gtk_color_dialog_set_title (color_dialog, "Part colour");
    cw_prop_color = gtk_color_dialog_button_new (color_dialog);
    g_object_unref (color_dialog);
    g_signal_connect (cw_prop_color, "notify::rgba",
                      G_CALLBACK (cw_on_prop_color), NULL);
    gtk_box_append (GTK_BOX (color_row), cw_prop_color);
    gtk_box_append (GTK_BOX (right), color_row);

    gtk_box_append (GTK_BOX (right), gtk_label_new ("Position (m)"));
    const char *axes [3] = {"X", "Y", "Z"};
    for (int a = 0; a < 3; a++) {
        GtkWidget *spin = gtk_spin_button_new_with_range (-1000.0, 1000.0, 0.05);
        gtk_widget_set_tooltip_text (spin, axes [a]);
        g_signal_connect (spin, "value-changed", G_CALLBACK (cw_on_pos_spin),
                          GINT_TO_POINTER (a));
        cw_prop_pos [a] = spin;
        gtk_box_append (GTK_BOX (right), spin);
    }
    cw_prop_dims = gtk_label_new ("-");
    gtk_label_set_xalign (GTK_LABEL (cw_prop_dims), 0.0f);
    cw_prop_mass = gtk_label_new ("-");
    gtk_label_set_xalign (GTK_LABEL (cw_prop_mass), 0.0f);
    gtk_box_append (GTK_BOX (right), cw_prop_dims);
    gtk_box_append (GTK_BOX (right), cw_prop_mass);

    GtkWidget *flag_row = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 6);
    cw_prop_visible = gtk_check_button_new_with_label ("Visible");
    g_signal_connect (cw_prop_visible, "toggled", G_CALLBACK (cw_on_prop_flag),
                      GINT_TO_POINTER (1));
    cw_prop_locked = gtk_check_button_new_with_label ("Locked");
    g_signal_connect (cw_prop_locked, "toggled", G_CALLBACK (cw_on_prop_flag),
                      GINT_TO_POINTER (0));
    gtk_box_append (GTK_BOX (flag_row), cw_prop_visible);
    gtk_box_append (GTK_BOX (flag_row), cw_prop_locked);
    gtk_box_append (GTK_BOX (right), flag_row);

    /* Phase 3 tool group: numbers go INTO the headless subtract helpers;
     * the derived readout comes back out of the headless analysis report.
     * No grammar field is added — a subtraction is just authored cubes. */
    gtk_box_append (GTK_BOX (right),
                    gtk_separator_new (GTK_ORIENTATION_HORIZONTAL));
    gtk_box_append (GTK_BOX (right),
                    gtk_label_new ("Subtract tool (cube target)"));
    GtkWidget *target_row = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
    gtk_box_append (GTK_BOX (target_row), gtk_label_new ("Target #"));
    cw_tool_target = gtk_spin_button_new_with_range (
        0.0, (gdouble) CAD_MAX_PARTS - 1.0, 1.0);
    gtk_spin_button_set_digits (GTK_SPIN_BUTTON (cw_tool_target), 0);
    gtk_widget_set_tooltip_text (
        cw_tool_target, "Part index (defaults to selection); must be a cube");
    gtk_box_append (GTK_BOX (target_row), cw_tool_target);
    gtk_box_append (GTK_BOX (right), target_row);

    gtk_box_append (GTK_BOX (right), gtk_label_new ("Void centre (target-local m)"));
    GtkWidget *center_row = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
    gtk_box_append (GTK_BOX (right),
                    gtk_label_new ("Void half-extents (m)"));
    GtkWidget *half_row = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
    for (int a = 0; a < 3; a++) {
        GtkWidget *center_spin = gtk_spin_button_new_with_range (
            -10.0, 10.0, 0.05);
        gtk_spin_button_set_digits (GTK_SPIN_BUTTON (center_spin), 3);
        gtk_widget_set_tooltip_text (center_spin, "Void centre coordinate");
        cw_tool_center [a] = center_spin;
        gtk_box_append (GTK_BOX (center_row), gtk_label_new (axes [a]));
        gtk_box_append (GTK_BOX (center_row), center_spin);

        GtkWidget *half_spin = gtk_spin_button_new_with_range (0.0, 10.0, 0.05);
        gtk_spin_button_set_digits (GTK_SPIN_BUTTON (half_spin), 3);
        gtk_spin_button_set_value (GTK_SPIN_BUTTON (half_spin), 0.25);
        gtk_widget_set_tooltip_text (half_spin, "Void half-extent");
        cw_tool_half [a] = half_spin;
        gtk_box_append (GTK_BOX (half_row), gtk_label_new (axes [a]));
        gtk_box_append (GTK_BOX (half_row), half_spin);
    }
    gtk_box_append (GTK_BOX (right), center_row);
    gtk_box_append (GTK_BOX (right), half_row);

    GtkWidget *radius_row = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
    gtk_box_append (GTK_BOX (radius_row), gtk_label_new ("Sphere radius"));
    cw_tool_radius = gtk_spin_button_new_with_range (0.0, 10.0, 0.05);
    gtk_spin_button_set_digits (GTK_SPIN_BUTTON (cw_tool_radius), 3);
    gtk_spin_button_set_value (GTK_SPIN_BUTTON (cw_tool_radius), 0.5);
    gtk_widget_set_tooltip_text (
        cw_tool_radius, "Inscribed cube envelope; never removes more");
    gtk_box_append (GTK_BOX (radius_row), cw_tool_radius);
    gtk_box_append (GTK_BOX (right), radius_row);

    GtkWidget *tool_buttons = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
    GtkWidget *box_btn = gtk_button_new_with_label ("Subtract box");
    g_signal_connect (box_btn, "clicked", G_CALLBACK (cw_on_subtract_box), NULL);
    GtkWidget *sphere_btn = gtk_button_new_with_label ("Subtract sphere");
    g_signal_connect (sphere_btn, "clicked",
                      G_CALLBACK (cw_on_subtract_sphere), NULL);
    gtk_box_append (GTK_BOX (tool_buttons), box_btn);
    gtk_box_append (GTK_BOX (tool_buttons), sphere_btn);
    gtk_box_append (GTK_BOX (right), tool_buttons);

    gtk_box_append (GTK_BOX (right),
                    gtk_separator_new (GTK_ORIENTATION_HORIZONTAL));
    gtk_box_append (GTK_BOX (right),
                    gtk_label_new ("Analysis (derived; never saved)"));
    cw_analysis_label = gtk_label_new ("-");
    gtk_label_set_xalign (GTK_LABEL (cw_analysis_label), 0.0f);
    gtk_label_set_wrap (GTK_LABEL (cw_analysis_label), TRUE);
    gtk_box_append (GTK_BOX (right), cw_analysis_label);

    /* The inspector is now taller than a bare property pane; keep it
     * scrollable without changing which design any widget reads. */
    GtkWidget *right_scroll = gtk_scrolled_window_new ();
    gtk_scrolled_window_set_min_content_width (
        GTK_SCROLLED_WINDOW (right_scroll), 270);
    gtk_scrolled_window_set_child (GTK_SCROLLED_WINDOW (right_scroll), right);
    gtk_widget_set_vexpand (right_scroll, TRUE);

    gtk_box_append (GTK_BOX (workspace), left);
    gtk_box_append (GTK_BOX (workspace), center);
    gtk_box_append (GTK_BOX (workspace), right_scroll);

    GtkWidget *box = gtk_box_new (GTK_ORIENTATION_VERTICAL, 4);
    gtk_box_append (GTK_BOX (box), bar);
    gtk_box_append (GTK_BOX (box), cw_status_label);
    gtk_box_append (GTK_BOX (box), workspace);
    gtk_window_set_child (GTK_WINDOW (cw_window), box);

    cw_timeout_id = g_timeout_add (16, cw_tick, NULL);
    cw_refresh_dropdown ();
    cw_refresh_panels ();
    cw_status_refresh ();
    gtk_window_present (GTK_WINDOW (cw_window));
    g_idle_add (cw_focus_viewport_idle, NULL);
}

int cad_window_active (void) {
    return (cw_window != NULL) ? 1 : 0;
}

cad_design *cad_window_design (void) {
    /* The window owns ONE design; menus and tests get a borrowed pointer,
     * never a second design or a snapshot that could go stale. */
    return cw_design_ready ? &cw_design : NULL;
}
