/* render_scene_staged.c — STAGED headless PPM renderer (spheres + cubes).
 * See render_scene_staged.h for the contract. */
#include "render_scene.h"
#include <stdio.h>
static int body_in_shape (const rigidbody *b, float x, float y) {
    switch (b->type) {
    case OBJECT_SPHERE: {
        float dx = x - b->position.x;
        float dy = y - b->position.y;
        float r = b->radius;
        if (!(r > 0.0f)) { return 0; }
        return (dx * dx + dy * dy) <= (r * r);
    }
    case OBJECT_CUBE: {
        return (x >= b->position.x - b->half_extensions.x &&
                x <= b->position.x + b->half_extensions.x &&
                y >= b->position.y - b->half_extensions.y &&
                y <= b->position.y + b->half_extensions.y);
    }
    default:
        return 0;
    }
}
static void shape_bounds (const rigidbody *b, float *lox, float *hix, float *loy, float *hiy) {
    switch (b->type) {
    case OBJECT_SPHERE:
        *lox = b->position.x - b->radius; *hix = b->position.x + b->radius;
        *loy = b->position.y - b->radius; *hiy = b->position.y + b->radius;
        break;
    case OBJECT_CUBE:
        *lox = b->position.x - b->half_extensions.x; *hix = b->position.x + b->half_extensions.x;
        *loy = b->position.y - b->half_extensions.y; *hiy = b->position.y + b->half_extensions.y;
        break;
    default:
        break;
    }
}
int mpe_render_scene_to_ppm (const physics_world *w, int width, int height,
                             const char *out_path) {
    if ((!w) || (!out_path) || width <= 0 || height <= 0) { return -1; }
    float xmin = 0.0f, xmax = 0.0f, ymin = 0.0f, ymax = 0.0f;
    int any = 0;
    for (int i = 0; i < w->body_count; i++) {
        const rigidbody *b = &w->bodies[i];
        switch (b->type) {
        case OBJECT_SPHERE:
        case OBJECT_CUBE:
            break;
        default:
            continue;
        }
        float lox, hix, loy, hiy;
        shape_bounds (b, &lox, &hix, &loy, &hiy);
        if (!any) { xmin = lox; xmax = hix; ymin = loy; ymax = hiy; any = 1; }
        else {
            if (lox < xmin) { xmin = lox; }
            if (hix > xmax) { xmax = hix; }
            if (loy < ymin) { ymin = loy; }
            if (hiy > ymax) { ymax = hiy; }
        }
    }
    if (!any) { return -1; }
    FILE *f = fopen (out_path, "wb");
    if (!f) { return -1; }
    if (fprintf (f, "P6\n%d %d\n255\n", width, height) < 0) { fclose (f); return -1; }
    for (int py = 0; py < height; py++) {
        float y = ymax - (float) py * (ymax - ymin) / (float) (height - 1 > 0 ? height - 1 : 1);
        for (int px = 0; px < width; px++) {
            float x = xmin + (float) px * (xmax - xmin) / (float) (width - 1 > 0 ? width - 1 : 1);
            int hit = 0;
            for (int i = 0; i < w->body_count; i++) {
                if (body_in_shape (&w->bodies[i], x, y)) { hit = 1; break; }
            }
            unsigned char rgb[3] = { hit ? 255 : 0, hit ? 255 : 0, hit ? 255 : 0 };
            if (fwrite (rgb, 1, 3, f) != 3) { fclose (f); return -1; }
        }
    }
    if (fclose (f) != 0) { return -1; }
    return 0;
}
