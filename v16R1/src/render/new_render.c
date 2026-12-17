/* GTK4-PREP: zero GUI headers in render (GL only). */
#include <epoxy/gl.h>
#include "../core/mpe_platform.h"
#include <epoxy/gl_generated.h>
#include "../core/physics_world.h"
#include "../core/rigidbody.h"
#include "../ecosystem/mpe_ecosystem.h"
#include "../config/mpe_config.h"
#include "../config/mpe_constants.h"
#include "../physics/broadphase.h"
#include "../ui_input/camera.h"
#include "shader_loading.h"
#include "sphere_meshing.h"
#include "cube_meshing.h"
#include "cylinder_meshing.h"
#include "hull_meshing.h" /* MIG WP2.6 2.6.6: catalog unit meshes */
#include "grid.h"
#include "traj_line.h"
#include "trail.h"
#include "../ui_input/ftc_traj.h"
#include "wireframe.h"
#include "../physics/spring_joint.h"
#include <sys/types.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
extern camera main_camera_fov;
extern mesh cube_mesh;
extern bool mig_editor_is_active (void);
extern bool mig_editor_com_position (vector3 *out);
/* MIG WP4 4.4: COM marker — forward declaration (defined at end of file). */
static void render_com_marker (math4 view_matrix, math4 projection_matrix);
static GLuint instanced_shader_program = 0;
static GLuint utility_shader_program = 0;
static struct {
    GLint projection_matrix_location;
    GLint view_matrix_location;
    GLint camera_position_location;
    GLint light_position_location;
    GLint ambient_strength_location;
    GLint specular_coeff_location;
    GLint specular_exponent_location;
} instanced_uniforms;
static struct {
    GLint projection_matrix_location;
    GLint view_matrix_location;
    GLint model_matrix_location;
    GLint normal_matrix_location;
    GLint object_colour_location;
    GLint camera_position_location;
    GLint light_position_location;
    GLint ambient_strength_location;
    GLint specular_coeff_location;
    GLint specular_exponent_location;
} utility_uniforms;
mesh sphere_mesh;
mesh cylinder_mesh;
typedef enum { render_uninitialized = 0, render_ok = 1, render_failed = -1 } render_status;
static render_status render_init_status = render_uninitialized;
static grid_mesh main_grid;
/* Purple predicted-trajectory polyline (ftc_traj.c fills the CPU points in
 * the tick; upload+draw happen here so every GL call is on the draw path). */
static traj_line_mesh main_traj;
static float *sphere_instances = NULL;
static float *cube_instances = NULL;
static float *cylinder_instances = NULL;
/* MIG WP2.6 2.6.6: hull instance buffers (one per catalog kind — the
 * draw loop packs per-kind, then each mesh draws its own count). */
static float *prism_instances = NULL;
static float *pyr4_instances = NULL;
static float *pyr3_instances = NULL;
static float *icosa_instances = NULL;
static float *ell_instances = NULL;
/* MIG WP4 4.4: COM marker cross (cyan, 3 axis-aligned lines at the edited
 * spec's COM). Static VAO/VBO initialized on first use. */
static GLuint com_cross_vao = 0;
static GLuint com_cross_vbo = 0;
static bool com_cross_gl_ready = false;
/* MIG WP2 2.7 (build plan §4): pack ONE instance for a composite part into
 * the per-type instance buffer through the same T*R*S composition the
 * primitive path uses (M[c][r] = R[c][r]*s[c], M[3][r] = t[r]). The part
 * world pose is body ∘ part-local: position = body_pos + R_body*local,
 * orientation = R_body ⊗ local (normalised — the exact composition the
 * 2.4 narrowphase ghost uses, physics_world.c mpe_composite_ghost_refresh,
 * so what you see is what collides). Scale comes from the part's own
 * primitive (unit meshes: sphere r; cylinder axle-X half-length/r; cube
 * half extensions). A part with an authored colour uses it; otherwise
 * the parent body's colour is the truth (weld/primitive-built
 * composites, which carry no authored appearance). Returns 0 when the
 * per-type instance guard is full (caller counts the drop). */
static int render_pack_composite_part (float *target_array, int *target_count, const vector3 *world_pos,
                                       const vector4 *world_ori, const composite_part *part,
                                       const vector3 *body_colour) {
    vector3 scale;
    /* WP7 7.0b defensive door: the caller skips void records (a void is
     * invisible AND its geometry would fall into the wrong per-type
     * branch here); reaching this point with one is a caller bug, so it
     * drops loudly through the same guard channel instead of packing a
     * phantom instance. */
    if (part -> is_void) { return 0; }
    if (part -> type == object_sphere) {
        scale = (vector3) {part -> radius, part -> radius, part -> radius};
    } else if (part -> type == object_cylinder) {
        /* Unit mesh: axle X half-length 1, radius 1 (see cylinder_meshing.h),
         * same column mapping as the primitive cylinder path. */
        scale = (vector3) {part -> cylinder_half_length, part -> radius, part -> radius};
    } else {
        scale = part -> half_extensions;
    }
    if ((*target_count) >= mpe_max_bodies) {
        return 0; /* mesh instance count guard (build plan §4 2.7): parts
                     are bounded by composite.max_parts, so the budget is
                     finite; overflow drops loudly, never silently. */
    }
    math4 rotation_matrix = vector4_to_math4 (*world_ori);
    float scale_comp [3] = {scale.x, scale.y, scale.z};
    math4 model_matrix = {{{0}}};
    for (int mc = 0; mc < 3; mc++) {
        for (int mr = 0; mr < 3; mr++) {
            model_matrix.matrix [mc][mr] = rotation_matrix.matrix [mc][mr] * scale_comp [mc];
        } model_matrix.matrix [mc][3] = 0.0f;
        model_matrix.matrix [3][mc] = (mc == 0) ? world_pos -> x
        : (mc == 1) ? world_pos -> y
        : world_pos -> z;
    } model_matrix.matrix [3][3] = 1.0f;
    int idx = (*target_count) * 19;
    math4_to_flat_array (model_matrix, &target_array [idx]);
    const vector3 *draw_colour = (part -> has_colour) ? &part -> colour : body_colour;
    target_array [idx + 16] = draw_colour -> x;
    target_array [idx + 17] = draw_colour -> y;
    target_array [idx + 18] = draw_colour -> z;
    (*target_count)++;
    return 1;
}
/* MIG WP2.6 2.6.6: pack ONE hull instance — same T*R*S composition and
 * 19-float layout as every instanced path; the caller picks the
 * per-kind target array and the catalog (s, s, h) scale (icosa uses
 * (s, s, s): its edge is s and h is unused). */
static void render_pack_hull (float *target_array, int *target_count, const rigidbody *rigid_body,
                              vector3 scale) {
    if ((*target_count) >= mpe_max_bodies) { return; }
    math4 rotation_matrix = vector4_to_math4 (rigid_body -> orientation);
    float scale_comp [3] = {scale.x, scale.y, scale.z};
    math4 model_matrix = {{{0}}};
    for (int mc = 0; mc < 3; mc++) {
        for (int mr = 0; mr < 3; mr++) {
            model_matrix.matrix [mc][mr] = rotation_matrix.matrix [mc][mr] * scale_comp [mc];
        } model_matrix.matrix [mc][3] = 0.0f;
        model_matrix.matrix [3][mc] = (mc == 0) ? rigid_body -> position.x
        : (mc == 1) ? rigid_body -> position.y
        : rigid_body -> position.z;
    } model_matrix.matrix [3][3] = 1.0f;
    int idx = (*target_count) * 19;
    math4_to_flat_array (model_matrix, &target_array [idx]);
    target_array [idx + 16] = rigid_body -> colour.x;
    target_array [idx + 17] = rigid_body -> colour.y;
    target_array [idx + 18] = rigid_body -> colour.z;
    (*target_count)++;
}
static void render_delete_gl_objects (void);
void render_cleanup (void);
void render_init (void) {
    /* Re-init safe: initialising twice used to either leak (re-running
     * creation) or wedge on stale state (early return). Tear down the
     * previous GL + CPU state first so re-init is a clean rebuild. A
     * previous failure simply retries. */
    if (render_init_status == render_ok) { render_cleanup (); }
    render_init_status = render_uninitialized;
    const char *shader_dir = getenv ("MPE_SHADER_DIR");
    char vs_path [512], fs_path [512], uvs_path [512], ufs_path [512];
    if (shader_dir && shader_dir [0]) {
        snprintf (vs_path, sizeof (vs_path), "%s/vertex_shader.glsl", shader_dir);
        snprintf (fs_path, sizeof (fs_path), "%s/fragment_shader.glsl", shader_dir);
        snprintf (uvs_path, sizeof (uvs_path), "%s/utility_vertex.glsl", shader_dir);
        snprintf (ufs_path, sizeof (ufs_path), "%s/utility_fragment.glsl", shader_dir);
    } else {
        snprintf (vs_path, sizeof (vs_path), "render/shaders/vertex_shader.glsl");
        snprintf (fs_path, sizeof (fs_path), "render/shaders/fragment_shader.glsl");
        snprintf (uvs_path, sizeof (uvs_path), "render/shaders/utility_vertex.glsl");
        snprintf (ufs_path, sizeof (ufs_path), "render/shaders/utility_fragment.glsl");
    }
    /* Installed fallback: <prefix>/share/mpe/shaders (see make install). */
    instanced_shader_program = create_shader_program (vs_path, fs_path);
    if (instanced_shader_program == 0) {
        char alt_vs [512], alt_fs [512];
        const char *home = mpe_home_dir ();
        if (home) {
            snprintf (alt_vs, sizeof (alt_vs), "%s/.local/share/mpe/shaders/vertex_shader.glsl", home);
            snprintf (alt_fs, sizeof (alt_fs), "%s/.local/share/mpe/shaders/fragment_shader.glsl", home);
            instanced_shader_program = create_shader_program (alt_vs, alt_fs);
        }
    } utility_shader_program = create_shader_program (uvs_path, ufs_path);
    if ((utility_shader_program == 0) && (instanced_shader_program != 0)) {
        /* DESPOT-2026-10-04: the utility shader had no ~/.local fallback
         * while the instanced one did — a missing utility file red-screened
         * the whole renderer even with a good instanced program. Retry it. */
        const char *home_u = mpe_home_dir ();
        if (home_u) {
            char alt_uvs [512], alt_ufs [512];
            snprintf (alt_uvs, sizeof (alt_uvs), "%s/.local/share/mpe/shaders/utility_vertex.glsl", home_u);
            snprintf (alt_ufs, sizeof (alt_ufs), "%s/.local/share/mpe/shaders/utility_fragment.glsl", home_u);
            utility_shader_program = create_shader_program (alt_uvs, alt_ufs);
        }
    }
    if ((instanced_shader_program == 0) || (utility_shader_program == 0)) {
        fprintf (stderr, "RENDER INIT FAILED: shader program creation failed (instanced=%u, utility=%u)\n",
                 instanced_shader_program, utility_shader_program);
        render_delete_gl_objects ();
        render_init_status = render_failed;
        return;
    }
    /* DESPOT-2026-10-04: glGetUniformLocation == -1 (renamed/missing GLSL
     * uniform) used to fail silently — every later glUniform is a
     * spec-defined no-op with wrong lighting and no diagnostic. Name the
     * missing uniform loudly; keep rendering (locations stay -1 = no-op). */
#define MPE_CHECK_UNIFORM(field, prog, name)                                                                           \
    do {                                                                                                               \
        (field) = glGetUniformLocation ((prog), (name));                                                               \
        if ((field) == -1) {                                                                                           \
            fprintf (stderr, "[render] WARNING: uniform '%s' not found (program %u)\n", (name), (unsigned) (prog));    \
        }                                                                                                              \
    } while (0)
    MPE_CHECK_UNIFORM (instanced_uniforms.projection_matrix_location, instanced_shader_program, "projection");
    MPE_CHECK_UNIFORM (instanced_uniforms.view_matrix_location, instanced_shader_program, "viewframe");
    MPE_CHECK_UNIFORM (instanced_uniforms.camera_position_location, instanced_shader_program, "camera_position");
    MPE_CHECK_UNIFORM (instanced_uniforms.light_position_location, instanced_shader_program, "light_position");
    MPE_CHECK_UNIFORM (instanced_uniforms.ambient_strength_location, instanced_shader_program, "u_ambient_strength");
    MPE_CHECK_UNIFORM (instanced_uniforms.specular_coeff_location, instanced_shader_program, "u_specular_coeff");
    MPE_CHECK_UNIFORM (instanced_uniforms.specular_exponent_location, instanced_shader_program, "u_specular_exponent");
    MPE_CHECK_UNIFORM (utility_uniforms.projection_matrix_location, utility_shader_program, "projection");
    MPE_CHECK_UNIFORM (utility_uniforms.view_matrix_location, utility_shader_program, "viewframe");
    MPE_CHECK_UNIFORM (utility_uniforms.model_matrix_location, utility_shader_program, "model");
    MPE_CHECK_UNIFORM (utility_uniforms.normal_matrix_location, utility_shader_program, "normal_matrix");
    MPE_CHECK_UNIFORM (utility_uniforms.object_colour_location, utility_shader_program, "object_colour");
    MPE_CHECK_UNIFORM (utility_uniforms.camera_position_location, utility_shader_program, "camera_position");
    MPE_CHECK_UNIFORM (utility_uniforms.light_position_location, utility_shader_program, "light_position");
#undef MPE_CHECK_UNIFORM
    grid_init (&main_grid, 250, 5);
    traj_line_init (&main_traj);
    trail_init ();
    init_sm_system (&sphere_mesh, 32, 32);
    cube_meshing_init ();
    init_cylinder_system (&cylinder_mesh, 24);
    hull_meshing_init (); /* MIG WP2.6 2.6.6: five catalog unit meshes. */
    sphere_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    cube_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    cylinder_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    prism_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    pyr4_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    pyr3_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    icosa_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    ell_instances = malloc (mpe_max_bodies * 19 * sizeof (float));
    if (!sphere_instances || !cube_instances || !cylinder_instances ||
        !prism_instances || !pyr4_instances || !pyr3_instances || !icosa_instances ||
        !ell_instances) {
        fprintf (stderr, "RENDER INIT FAILED: instance buffer OOM\n");
        free (sphere_instances);
        sphere_instances = NULL;
        free (cube_instances);
        cube_instances = NULL;
        free (cylinder_instances);
        cylinder_instances = NULL;
        free (prism_instances);
        prism_instances = NULL;
        free (pyr4_instances);
        pyr4_instances = NULL;
        free (pyr3_instances);
        pyr3_instances = NULL;
        free (icosa_instances);
        icosa_instances = NULL;
        free (ell_instances);
        ell_instances = NULL;
        render_delete_gl_objects ();
        render_init_status = render_failed;
        return;
    } render_init_status = render_ok;
} /* Delete one instanced mesh's GL objects (all ids zero-guarded so a
 * context-less or repeated cleanup is a safe no-op). */
static void render_delete_mesh (mesh *mesh_object) {
    if (!mesh_object)
        return;
    if (mesh_object -> vertex_array_object) {
        glDeleteVertexArrays (1, &mesh_object -> vertex_array_object);
        mesh_object -> vertex_array_object = 0;
    }
    if (mesh_object -> vertex_buffer_object) {
        glDeleteBuffers (1, &mesh_object -> vertex_buffer_object);
        mesh_object -> vertex_buffer_object = 0;
    }
    if (mesh_object -> element_buffer_object) {
        glDeleteBuffers (1, &mesh_object -> element_buffer_object);
        mesh_object -> element_buffer_object = 0;
    }
    if (mesh_object -> wireframe_element_buffer_object) {
        glDeleteBuffers (1, &mesh_object -> wireframe_element_buffer_object);
        mesh_object -> wireframe_element_buffer_object = 0;
    }
    if (mesh_object -> instance_vbo) {
        glDeleteBuffers (1, &mesh_object -> instance_vbo);
        mesh_object -> instance_vbo = 0;
    } mesh_object -> index_count = 0;
    mesh_object -> wireframe_index_count = 0;
    mesh_object -> instance_capacity = 0;
} /* Unconditional GL teardown shared by render_cleanup and the mid-init
 * failure paths (which run with a current context but a not-yet-ok
 * status). All ids are zero-guarded. */
static void render_delete_gl_objects (void) {
    if (instanced_shader_program) {
        glDeleteProgram (instanced_shader_program);
        instanced_shader_program = 0;
    }
    if (utility_shader_program) {
        glDeleteProgram (utility_shader_program);
        utility_shader_program = 0;
    } render_delete_mesh (&sphere_mesh);
    render_delete_mesh (&cube_mesh);
    render_delete_mesh (&cylinder_mesh);
    render_delete_mesh (&prism_mesh); /* MIG WP2.6 2.6.6 */
    render_delete_mesh (&pyr4_mesh);
    render_delete_mesh (&pyr3_mesh);
    render_delete_mesh (&icosa_mesh);
    render_delete_mesh (&ell_mesh);
    if (main_grid.vertex_array_object) {
        glDeleteVertexArrays (1, &main_grid.vertex_array_object);
        main_grid.vertex_array_object = 0;
    }
    if (main_grid.vertex_buffer_object) {
        glDeleteBuffers (1, &main_grid.vertex_buffer_object);
        main_grid.vertex_buffer_object = 0;
    } main_grid.line_vertex_count = 0;
    traj_line_cleanup (&main_traj);
    trail_cleanup ();
    wireframe_invalidate_cache ();
    grid_invalidate_cache ();
}
void render_cleanup (void) {
    /* GL objects: the old cleanup freed only the CPU instance buffers and
     * leaked every program/VAO/VBO on each init/cleanup cycle. Delete them
     * here (callers run on the GL thread with the context current — see
     * root_gtk destroy paths). Gated on render_ok so a context-less or
     * repeated cleanup never issues GL calls for objects that were never
     * created; every id is additionally zero-guarded. Uniform caches in
     * wireframe/grid are invalidated because GL reuses deleted ids. */
    if (render_init_status == render_ok) { render_delete_gl_objects (); }
    if (sphere_instances) {
        free (sphere_instances);
        sphere_instances = NULL;
    }
    if (cube_instances) {
        free (cube_instances);
        cube_instances = NULL;
    }
    if (cylinder_instances) {
        free (cylinder_instances);
        cylinder_instances = NULL;
    }
    if (prism_instances) {
        free (prism_instances);
        prism_instances = NULL;
    }
    if (pyr4_instances) {
        free (pyr4_instances);
        pyr4_instances = NULL;
    }
    if (pyr3_instances) {
        free (pyr3_instances);
        pyr3_instances = NULL;
    }
    if (icosa_instances) {
        free (icosa_instances);
        icosa_instances = NULL;
    }
    if (ell_instances) {
        free (ell_instances);
        ell_instances = NULL;
    } render_init_status = render_uninitialized;
} /* Primary-world-only renderer: draws physics_world_get_primary().
 * TODO(world-param): take an explicit physics_world* so headless/secondary
 * worlds can render without relying on the app-owned primary. */
void render_scene_current (int widget_width, int widget_height) {
    if (widget_width <= 0 || widget_height <= 0) { return; }
    /* DESPOT-2026-09-29: this guarded only render_failed. render_uninitialized
     * fell through, and the three instance buffers are NULL until render_init()
     * mallocs them, so the body loop wrote through a null pointer:
     *   target_array = sphere_instances;   -> NULL
     *   math4_to_flat_array(m, &target_array[idx]);  -> write to address 0
     * Reachable: root_gtk.c connects the window "destroy" handler to
     * render_cleanup (which frees the buffers and resets the status to
     * render_uninitialized) independently of the "render" signal, so a frame
     * delivered during teardown with body_count > 0 writes through 0. */
    if (render_init_status == render_uninitialized) {
        glViewport (0, 0, widget_width, widget_height);
        glClearColor (0.05f, 0.05f, 0.1f, 1.0f);
        glClear (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        return;
    }
    if (render_init_status == render_failed) {
        glViewport (0, 0, widget_width, widget_height);
        glClearColor (0.5f, 0.0f, 0.0f, 1.0f);
        glClear (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        return;
    } glViewport (0, 0, widget_width, widget_height);
    glClearColor (0.05f, 0.05f, 0.1f, 1.0f);
    glClear (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    float window_aspect_ratio = (float) (widget_width) / (float) (widget_height);
    math4 projection_matrix = math4_perspective_fov (degrad * 45.0f, window_aspect_ratio, 0.1f, 1000.0f);
    float projection_matrix_flat_array [16];
    math4_to_flat_array (projection_matrix, projection_matrix_flat_array);
    math4 view_matrix =
        math4_look_view (main_camera_fov.position, main_camera_fov.forward_vector, main_camera_fov.vertical_vector);
    float view_matrix_flat_array [16];
    math4_to_flat_array (view_matrix, view_matrix_flat_array);
    grid_render (&main_grid, utility_shader_program, view_matrix, projection_matrix);
    /* Purple predicted shot path (ftc_traj.c). Upload here, not in the tick,
     * so the GL context is current; ftc_traj.c only fills CPU points. */
    {
        const vector3 *tpts = NULL;
        int tn = ftc_traj_points (&tpts);
        if (tn >= 2) {
            traj_line_update (&main_traj, tpts, tn);
            traj_line_render (&main_traj, utility_shader_program, view_matrix, projection_matrix);
        }
    }
    /* Optional ecosystem 3D pass (PotatoWorld voxel terrain). Additive
     * interface: no-op when no attached bundle exports view hooks. The
     * matrices are the same column-major GL upload buffers used above. */
    {
        const float camera_position [3] = {
            main_camera_fov.position.x, main_camera_fov.position.y, main_camera_fov.position.z
        };
        const float camera_forward [3] = {
            main_camera_fov.forward_vector.x, main_camera_fov.forward_vector.y,
            main_camera_fov.forward_vector.z
        };
        mpe_ecosystem_render (physics_world_get_primary (), projection_matrix_flat_array,
                              view_matrix_flat_array, camera_position, camera_forward);
    }
    /* Frustum culling: extract the six inward-facing planes from the
     * column-major view-projection matrix (Gribb/Hartmann) and skip
     * packing/uploading/drawing fully-outside bodies. Bounding spheres
     * come from broadphase_bounding_radius (rotation-invariant, never
     * wrongly excludes). Zero persistent memory: planes live on stack. */
    math4 view_projection = math4_multiplication (projection_matrix, view_matrix);
    /* DESPOT-2026-09-29: the plane extraction and the sphere test now live in
     * math4_special.h so the shipped culler is reachable from a headless test
     * (mpe_t_frustum_culler). Previously it was inline here, in a GL function
     * nothing could call, so no gate ever executed the real culler. */
    float frustum_planes [6][4];
    math4_frustum_planes (view_projection, frustum_planes);
    int sphere_inst_count = 0;
    int cube_inst_count = 0;
    int cylinder_inst_count = 0;
    int prism_inst_count = 0; /* MIG WP2.6 2.6.6 */
    int pyr4_inst_count = 0;
    int pyr3_inst_count = 0;
    int icosa_inst_count = 0;
    int ell_inst_count = 0;
    int dropped_instances = 0; /* MIG WP2 2.7: per-frame part-drop count. */
    for (int object_index = 0; object_index < (physics_world_get_primary () -> body_count); object_index++) {
        rigidbody *rigid_body = &(physics_world_get_primary () -> bodies) [object_index];
        /* DESPOT-2026-10-04: a NaN body used to poison the instance buffer
         * (NaN model matrix → NaN vertices → driver-dependent garbage or
         * worse). Skip non-finite bodies loudly; the physics side already
         * counts them and the save path refuses to persist them. */
        if ((!isfinite (rigid_body -> position.x)) || (!isfinite (rigid_body -> position.y)) ||
            (!isfinite (rigid_body -> position.z)) || (!isfinite (rigid_body -> orientation.w)) ||
            (!isfinite (rigid_body -> orientation.x)) || (!isfinite (rigid_body -> orientation.y)) ||
            (!isfinite (rigid_body -> orientation.z))) {
            fprintf (stderr, "[render] WARNING: skipping non-finite body %d\n", object_index);
            continue;
        }
        /* Sphere-vs-frustum: culled only when fully outside one plane. */
        {
            float bound = broadphase_bounding_radius (rigid_body);
            if (!math4_frustum_sphere_visible (frustum_planes, rigid_body -> position.x, rigid_body -> position.y,
                                               rigid_body -> position.z, bound)) {
                continue;
            }
        }
        /* MIG WP2.6 2.6.6: a hull body draws from its catalog unit mesh
         * (hull_meshing.c — built from the same mig_hull builders the
         * collision pools use, COM-frame at unit s=h=1). The stamped
         * (kind, s, h) scale it: stored verts == unit verts · (s, s, h)
         * exactly (the 2.6.6 gate pins the affine identity), so the
         * drawn surface IS the collision surface. Per-kind instance
         * arrays; the icosahedron's edge is s and h is unused. Kind 0
         * IS the prism, so the default case is the prism too. */
        if (rigid_body -> type == object_hull) {
            float *target_array;
            int *target_count;
            float sx = rigid_body -> hull_size_s, sz = rigid_body -> hull_size_h;
            switch (rigid_body -> hull_kind) {
                case 1: target_array = pyr4_instances; target_count = &pyr4_inst_count; break;
                case 2: target_array = pyr3_instances; target_count = &pyr3_inst_count; break;
                case 3: target_array = icosa_instances; target_count = &icosa_inst_count; sz = sx; break;
                case 4: target_array = ell_instances; target_count = &ell_inst_count; break;
                default: target_array = prism_instances; target_count = &prism_inst_count; break;
            }
            render_pack_hull (target_array, target_count, rigid_body, (vector3) {sx, sx, sz});
            continue;
        }
        /* MIG WP2 2.7: a composite draws per PART — the sphere-backed
         * covering body (radius = authored bound) is a physics envelope,
         * not geometry, and drawing it instead would show one giant sphere
         * around the assembly. Each active part is packed into the same
         * three instanced paths with its composed pose; the part-pool
         * slice is bounds-checked exactly like every other consumer.
         * no_collide stays body-level exactly as for primitives (it gates
         * collision, physics_world.c:1592 — never visibility). */
        if (rigid_body -> type == object_composite) {
            const physics_world *rw = physics_world_get_primary ();
            for (int pi = 0; pi < rigid_body -> composite_part_count; pi++) {
                long slot = (long) rigid_body -> part_base + (long) pi;
                if ((slot < 0) || (slot >= (long) rw -> composite_part_count)) { continue; }
                const composite_part *part = &rw -> composite_parts [slot];
                /* WP7 7.0b: a void part renders NOTHING — invisible by
                 * definition, and the type dispatch below would fall
                 * into a wrong per-type branch for a twin record. */
                if ((!part -> active) || (part -> is_void)) { continue; }
                vector3 part_pos = vector3_addition (
                    rigid_body -> position,
                    vector4_rotate_to_vector3 (rigid_body -> orientation, part -> local_position));
                vector4 part_ori = vector4_normalisation (vector4_multiplication (rigid_body -> orientation,
                                                                                  part -> local_orientation));
                float *target_array;
                int *target_count;
                if (part -> type == object_sphere) {
                    target_array = sphere_instances;
                    target_count = &sphere_inst_count;
                } else if (part -> type == object_cylinder) {
                    target_array = cylinder_instances;
                    target_count = &cylinder_inst_count;
                } else {
                    target_array = cube_instances;
                    target_count = &cube_inst_count;
                }
                if (!render_pack_composite_part (target_array, target_count, &part_pos, &part_ori, part,
                                                 &rigid_body -> colour)) {
                    dropped_instances++;
                }
            }
            continue;
        }
        /* Direct T*R*S composition (~20 flops) instead of two full 4x4
         * multiplies (~128): M[c][r] = R[c][r]*s[c], M[c][3] = 0,
         * M[3][r] = t[r], M[3][3] = 1. Render-only path (no physics
         * impact); also why hand-SIMD stops here — the solver's
         * bit-determinism discipline (-ffp-contract=off, fixed op order)
         * outranks single-digit-% CPU gains. See ENABLE_NATIVE for the
         * opt-in auto-vectorized build. */
        math4 rotation_matrix = vector4_to_math4 (rigid_body -> orientation);
        vector3 model_scale;
        if (rigid_body -> type == object_sphere) {
            model_scale = (vector3) {rigid_body -> radius, rigid_body -> radius, rigid_body -> radius};
        } else if (rigid_body -> type == object_cylinder) {
            /* Unit mesh: axle X half-length 1, radius 1 (see
             * cylinder_meshing.h): scale columns to (h, r, r). */
            model_scale = (vector3) {rigid_body -> cylinder_half_length, rigid_body -> radius, rigid_body -> radius};
        } else { model_scale = rigid_body -> half_extensions; }
        float scale_comp [3] = {model_scale.x, model_scale.y, model_scale.z};
        math4 model_matrix = {{{0}}};
        for (int mc = 0; mc < 3; mc++) {
            for (int mr = 0; mr < 3; mr++) {
                model_matrix.matrix [mc][mr] = rotation_matrix.matrix [mc][mr] * scale_comp [mc];
            } model_matrix.matrix [mc][3] = 0.0f;
            model_matrix.matrix [3][mc] = (mc == 0) ? rigid_body -> position.x
            : (mc == 1) ? rigid_body -> position.y
            : rigid_body -> position.z;
        } model_matrix.matrix [3][3] = 1.0f;
        float *target_array;
        int *target_count;
        if (rigid_body -> type == object_sphere) {
            target_array = sphere_instances;
            target_count = &sphere_inst_count;
        } else if (rigid_body -> type == object_cylinder) {
            target_array = cylinder_instances;
            target_count = &cylinder_inst_count;
        } else {
            target_array = cube_instances;
            target_count = &cube_inst_count;
        }
        if ((*target_count) < mpe_max_bodies) {
            int idx = (*target_count) * 19;
            math4_to_flat_array (model_matrix, &target_array [idx]);
            target_array [idx + 16] = rigid_body -> colour.x;
            target_array [idx + 17] = rigid_body -> colour.y;
            target_array [idx + 18] = rigid_body -> colour.z;
            (*target_count)++;
        }
    } glUseProgram (instanced_shader_program);
    glUniformMatrix4fv (instanced_uniforms.projection_matrix_location, 1, GL_FALSE, projection_matrix_flat_array);
    glUniformMatrix4fv (instanced_uniforms.view_matrix_location, 1, GL_FALSE, view_matrix_flat_array);
    glUniform3f (instanced_uniforms.camera_position_location, main_camera_fov.position.x, main_camera_fov.position.y,
                 main_camera_fov.position.z);
    glUniform3f (instanced_uniforms.light_position_location, g_cfg.render.light_x, g_cfg.render.light_y,
                 g_cfg.render.light_z);
    glUniform1f (instanced_uniforms.ambient_strength_location, g_cfg.render.ambient_strength);
    glUniform1f (instanced_uniforms.specular_coeff_location, g_cfg.render.specular_coeff);
    glUniform1f (instanced_uniforms.specular_exponent_location, g_cfg.render.specular_exponent);
    if (sphere_inst_count > 0 && sphere_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, sphere_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, sphere_inst_count * 19 * sizeof (float), sphere_instances);
        glBindVertexArray (sphere_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, sphere_mesh.index_count, GL_UNSIGNED_INT, 0, sphere_inst_count);
    }
    if (cube_inst_count > 0 && cube_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, cube_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, cube_inst_count * 19 * sizeof (float), cube_instances);
        glBindVertexArray (cube_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, cube_mesh.index_count, GL_UNSIGNED_INT, 0, cube_inst_count);
    }
    if (cylinder_inst_count > 0 && cylinder_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, cylinder_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, cylinder_inst_count * 19 * sizeof (float), cylinder_instances);
        glBindVertexArray (cylinder_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, cylinder_mesh.index_count, GL_UNSIGNED_INT, 0, cylinder_inst_count);
    }
    /* MIG WP2.6 2.6.6: the five catalog hull meshes, guarded on both the
     * frame's instance count and the mesh actually building at init. */
    if (prism_inst_count > 0 && prism_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, prism_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, prism_inst_count * 19 * sizeof (float), prism_instances);
        glBindVertexArray (prism_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, prism_mesh.index_count, GL_UNSIGNED_INT, 0, prism_inst_count);
    }
    if (pyr4_inst_count > 0 && pyr4_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, pyr4_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, pyr4_inst_count * 19 * sizeof (float), pyr4_instances);
        glBindVertexArray (pyr4_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, pyr4_mesh.index_count, GL_UNSIGNED_INT, 0, pyr4_inst_count);
    }
    if (pyr3_inst_count > 0 && pyr3_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, pyr3_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, pyr3_inst_count * 19 * sizeof (float), pyr3_instances);
        glBindVertexArray (pyr3_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, pyr3_mesh.index_count, GL_UNSIGNED_INT, 0, pyr3_inst_count);
    }
    if (icosa_inst_count > 0 && icosa_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, icosa_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, icosa_inst_count * 19 * sizeof (float), icosa_instances);
        glBindVertexArray (icosa_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, icosa_mesh.index_count, GL_UNSIGNED_INT, 0, icosa_inst_count);
    }
    if (ell_inst_count > 0 && ell_mesh.index_count > 0) {
        glBindBuffer (GL_ARRAY_BUFFER, ell_mesh.instance_vbo);
        glBufferSubData (GL_ARRAY_BUFFER, 0, ell_inst_count * 19 * sizeof (float), ell_instances);
        glBindVertexArray (ell_mesh.vertex_array_object);
        glDrawElementsInstanced (GL_TRIANGLES, ell_mesh.index_count, GL_UNSIGNED_INT, 0, ell_inst_count);
    } glBindVertexArray (0);
    spring_joint_render (utility_shader_program, view_matrix, projection_matrix);
    /* SANDBOX S3: the selected object's motion trail — cyan polyline of
     * its recent positions, drawn ONLY while something is selected
     * (trail_note_tick fills it once per simulated tick). */
    trail_render (utility_shader_program, view_matrix, projection_matrix);
    /* MIG WP4 4.4: COM marker — cyan cross at the edited spec's COM,
     * drawn when the editor is open and has a valid spec. */
    render_com_marker (view_matrix, projection_matrix);
    wireframe_render_selected_object (utility_shader_program, view_matrix, projection_matrix);
    if (dropped_instances > 0) {
        /* Mesh instance count guard overflow (build plan §4 2.7): name the
         * drop instead of silently missing parts. One line per frame; the
         * budget is per mesh type (mpe_max_bodies instances, the VBO size),
         * finite because parts are bounded by composite.max_parts. */
        fprintf (stderr, "[render] WARNING: dropped %d composite part instance(s) (per-type instance budget %d)\n",
                 dropped_instances, (int) mpe_max_bodies);
    }
    /* DESPOT-2026-10-04: zero glGetError coverage meant every GL misuse
     * above (zero VBO/VAO, bad enum, torn context) failed silently. Drain
     * the error queue once per frame and name it — one bounded stderr line
     * per code, not per call. */
    {
        GLenum render_err = glGetError ();
        if (render_err != GL_NO_ERROR) {
            fprintf (stderr, "[render] WARNING: glGetError=0x%x in render_scene_current\n", (unsigned) render_err);
            while (glGetError () != GL_NO_ERROR) {
            }
        }
    }
}

/* MIG WP4 4.4: COM marker — a 3-axis cross at the edited spec's COM,
 * drawn with the utility shader when the editor is open and valid.
 * X=red, Y=green, Z=blue; 0.15 m arm length. */
static void render_com_marker (math4 view_matrix, math4 projection_matrix) {
    if (!mig_editor_is_active ()) { return; }
    vector3 com;
    if (!mig_editor_com_position (&com)) { return; }
    /* Lazy GL object init: one VAO + VBO holding 3 axis-aligned lines
     * crossing at the origin (local space). */
    if (!com_cross_gl_ready) {
        float size = 0.15f;
        float verts [18] = {
            -size, 0.0f, 0.0f,   size, 0.0f, 0.0f,   /* X axis */
             0.0f, -size, 0.0f,  0.0f,  size, 0.0f,   /* Y axis */
             0.0f, 0.0f, -size,  0.0f,  0.0f,  size    /* Z axis */
        };
        glGenVertexArrays (1, &com_cross_vao);
        glGenBuffers (1, &com_cross_vbo);
        glBindVertexArray (com_cross_vao);
        glBindBuffer (GL_ARRAY_BUFFER, com_cross_vbo);
        glBufferData (GL_ARRAY_BUFFER, sizeof (verts), verts, GL_STATIC_DRAW);
        glEnableVertexAttribArray (0);
        glVertexAttribPointer (0, 3, GL_FLOAT, GL_FALSE, 0, (void *) 0);
        glEnableVertexAttribArray (1);
        glVertexAttribPointer (1, 3, GL_FLOAT, GL_FALSE, 0, (void *) 0);
        glBindVertexArray (0);
        com_cross_gl_ready = true;
    }
    math4 model = math4_translation (com);
    float model_flat [16];
    math4_to_flat_array (model, model_flat);
    float normal_flat [9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    float view_flat [16], proj_flat [16];
    math4_to_flat_array (view_matrix, view_flat);
    math4_to_flat_array (projection_matrix, proj_flat);
    glUseProgram (utility_shader_program);
    glUniformMatrix4fv (utility_uniforms.model_matrix_location, 1, GL_FALSE, model_flat);
    glUniformMatrix4fv (utility_uniforms.view_matrix_location, 1, GL_FALSE, view_flat);
    glUniformMatrix4fv (utility_uniforms.projection_matrix_location, 1, GL_FALSE, proj_flat);
    glUniformMatrix3fv (utility_uniforms.normal_matrix_location, 1, GL_FALSE, normal_flat);
    glUniform3f (utility_uniforms.camera_position_location,
                 main_camera_fov.position.x, main_camera_fov.position.y, main_camera_fov.position.z);
    glUniform3f (utility_uniforms.light_position_location,
                 g_cfg.render.light_x, g_cfg.render.light_y, g_cfg.render.light_z);
    glUniform1f (utility_uniforms.ambient_strength_location, g_cfg.render.ambient_strength);
    glUniform1f (utility_uniforms.specular_coeff_location, g_cfg.render.specular_coeff);
    glUniform1f (utility_uniforms.specular_exponent_location, g_cfg.render.specular_exponent);
    glBindVertexArray (com_cross_vao);
    const vector3 axis_colours [3] = {
        {1.0f, 0.0f, 0.0f}, /* X: red */
        {0.0f, 1.0f, 0.0f}, /* Y: green */
        {0.0f, 0.0f, 1.0f}  /* Z: blue */
    };
    for (int axis = 0; axis < 3; axis++) {
        glUniform3f (utility_uniforms.object_colour_location,
                     axis_colours [axis].x, axis_colours [axis].y, axis_colours [axis].z);
        glDrawArrays (GL_LINES, axis * 2, 2);
    }
    glBindVertexArray (0);
}
