/* render_scene.h — headless PPM renderer (spheres + cubes).
 *
 * Software rasterizer: orthographic camera (looking down -Z, up +Y,
 * right +X), so world (x,y) maps linearly onto the image plane.
 * Draws sphere bodies (point-disk test) and cube bodies (axis-aligned
 * slab test) in white on a black background. Cylinders, composites
 * and hulls are not rasterized in this slice.
 */
#ifndef render_scene_h
#define render_scene_h
#include "../core/physics_world.h"
int mpe_render_scene_to_ppm (const physics_world *w, int width, int height,
                             const char *out_path);
#endif /* render_scene_h */
