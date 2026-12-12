/* small_engine_cli.c — standalone scene CLI (mpe-small).
 *
 * check/info/run commands over scene files. Uses current scene v203 +
 * physics world. Not part of the engine binary.
 * Commands:
 *   mpe-small check <scene.mpscene>
 *   mpe-small info  <scene.mpscene>
 *   mpe-small run   <scene.mpscene> [--steps N] [--dt SECONDS] [--out PATH]
 *
 * No renderer, prefab, asset conversion, scripting, or MFS.
 */
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core/mpe_version.h"
#include "core/physics_world.h"
#include "scene/scene_load.h"
#include "scene/scene_saving.h"
#include "config/mpe_config.h"

/* scene_loading uses scene_init hooks; full apps provide them. */
int scene_loading (const char *file_source_path);
int save_scene (const char *file_destination_path);

static int world_finite (const physics_world *w) {
    if (!w) { return 0; }
    for (int i = 0; i < w -> body_count; i++) {
        const rigidbody *b = &w -> bodies [i];
        const float vals [] = {b -> position.x, b -> position.y, b -> position.z,
                               b -> velocity.x, b -> velocity.y, b -> velocity.z,
                               b -> angular_velocity.x, b -> angular_velocity.y, b -> angular_velocity.z,
                               b -> orientation.w, b -> orientation.x, b -> orientation.y, b -> orientation.z,
                               b -> mass, b -> radius};
        for (size_t k = 0; k < sizeof (vals) / sizeof (vals [0]); k++) { if (!isfinite (vals [k])) { return 0; } }
    } return 1;
}
static int parse_positive_long (const char *s, long lo, long hi, long *out) {
    if (!s || !*s || !out) { return 0; }
    errno = 0; char *end = NULL; long v = strtol (s, &end, 10);
    if (errno || !end || *end != '\0' || v < lo || v > hi) { return 0; }
    *out = v; return 1;
}
static int parse_positive_float (const char *s, float lo, float hi, float *out) {
    if (!s || !*s || !out) { return 0; }
    errno = 0; char *end = NULL; float v = strtof (s, &end);
    if (errno || !end || *end != '\0' || !isfinite (v) || v < lo || v > hi) { return 0; }
    *out = v; return 1;
}
static const char *type_name (object_type t) {
    switch (t) {
    case object_sphere: return "sphere"; case object_cube: return "cube"; case object_cylinder: return "cylinder";
    case object_custom: return "custom"; case object_composite: return "composite"; case object_hull: return "hull";
    default: return "unknown";
    }
}
static int load_scene_or_die (const char *path) {
    if (!path || !*path) { fprintf (stderr, "mpe-small: empty scene path\n"); return 0; }
    if (!scene_loading (path)) { fprintf (stderr, "mpe-small: scene load refused: %s\n", path); return 0; }
    if (!world_finite (physics_world_get_primary ())) { fprintf (stderr, "mpe-small: loaded scene has non-finite state\n"); return 0; }
    return 1;
}
static void print_info (const physics_world *w, const char *path) {
    int counts [6] = {0};
    float total_mass = 0.0f; int sleeping = 0; int kinematic = 0; int static_bodies = 0;
    vector3 lo = {1e30f,1e30f,1e30f}, hi = {-1e30f,-1e30f,-1e30f};
    int have_bounds = 0;
    for (int i = 0; i < w -> body_count; i++) {
        const rigidbody *b = &w -> bodies [i];
        if ((int) b -> type >= 0 && (int) b -> type < 6) { counts [(int) b -> type]++; }
        total_mass += b -> mass; sleeping += b -> is_sleeping ? 1 : 0; kinematic += b -> kinematic ? 1 : 0; static_bodies += b -> static_state ? 1 : 0;
        float extent = b -> radius > 0.0f ? b -> radius : 0.0f;
        vector3 p0 = {b -> position.x - extent, b -> position.y - extent, b -> position.z - extent};
        vector3 p1 = {b -> position.x + extent, b -> position.y + extent, b -> position.z + extent};
        if (!have_bounds) {
            lo = p0; hi = p1; have_bounds = 1;
        } else {
            if (p0.x < lo.x) { lo.x = p0.x; }
            if (p0.y < lo.y) { lo.y = p0.y; }
            if (p0.z < lo.z) { lo.z = p0.z; }
            if (p1.x > hi.x) { hi.x = p1.x; }
            if (p1.y > hi.y) { hi.y = p1.y; }
            if (p1.z > hi.z) { hi.z = p1.z; }
        }
    }
    printf ("scene: %s\n", path);
    printf ("version: %s\n", a3_version_string);
    printf ("bodies: %d (sleeping=%d kinematic=%d static=%d)\n", w -> body_count, sleeping, kinematic, static_bodies);
    printf ("total_mass: %.9g\n", total_mass);
    for (int i=0;i<6;i++) { if (counts[i]) printf("type.%s: %d\n", type_name ((object_type) i), counts[i]); }
    printf ("joints.spring: %d\n", w -> spring_joint_count);
    printf ("joints.revolute: %d\n", w -> revolute_constraint_count);
    printf ("composite_parts: %d\n", w -> composite_part_count);
    printf ("hull_vertices: %d\n", w -> hull_vert_count);
    printf ("hull_faces: %d\n", w -> hull_face_count);
    if (have_bounds) printf ("bounds_min: %.6g %.6g %.6g\nbounds_max: %.6g %.6g %.6g\n",lo.x,lo.y,lo.z,hi.x,hi.y,hi.z);
}
static int usage (void) {
    fprintf (stderr,
        "usage:\n"
        "  mpe-small check <scene>\n"
        "  mpe-small info  <scene>\n"
        "  mpe-small run   <scene> [--steps N] [--dt SECONDS] [--out PATH]\n");
    return 2;
}
int main (int argc, char **argv) {
    if (argc < 3) { return usage (); }
    const char *command = argv[1], *path = argv[2];
    mpe_config_init();
    physics_world *w = physics_world_get_primary ();
    physics_world_init (w); constraint_pool_init (w);
    if (!load_scene_or_die (path)) { physics_world_cleanup (w); return 1; }
    int rc = 0;
    if (strcmp (command, "check") == 0) {
        printf ("check: ok bodies=%d joints=%d composite_parts=%d\n", w -> body_count, w -> spring_joint_count + w -> revolute_constraint_count, w -> composite_part_count);
    } else if (strcmp (command, "info") == 0) { print_info (w, path); }
    else if (strcmp (command, "run") == 0) {
        long steps = 1; float dt = 1.0f / 60.0f; const char *out = NULL;
        for (int i=3; i<argc; i++) {
            if (strcmp (argv[i], "--steps") == 0 && i + 1 < argc) { if (!parse_positive_long(argv[++i],0,1000000,&steps)){fprintf(stderr,"bad --steps\n");rc=2;} }
            else if (strcmp (argv[i], "--dt") == 0 && i + 1 < argc) { if (!parse_positive_float(argv[++i],0.000001f,0.1f,&dt)){fprintf(stderr,"bad --dt\n");rc=2;} }
            else if (strcmp (argv[i], "--out") == 0 && i + 1 < argc) { out = argv[++i]; }
            else { fprintf(stderr,"unknown arg: %s\n",argv[i]); rc=2; }
        }
        if (rc == 0) {
            for (long k=0;k<steps;k++) { physics_world_step (w, dt); }
            if (!world_finite (w)) { fprintf(stderr,"mpe-small: simulation produced non-finite state\n"); rc=1; }
            if (rc == 0 && out) { if (!save_scene (out)) { fprintf(stderr,"mpe-small: output save failed: %s\n",out); rc=1; } }
            printf ("run: steps=%ld dt=%.9g bodies=%d finite=%d out=%s\n", steps, dt, w -> body_count, world_finite(w), out?out:"-");
        }
    } else { rc = usage (); }
    physics_world_cleanup (w); return rc;
}
