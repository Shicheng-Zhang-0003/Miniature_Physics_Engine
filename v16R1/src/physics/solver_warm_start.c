#include "solver_warm_start.h"
#include <math.h>

static bool v3_finite (vector3 v) {return isfinite (v.x) && isfinite (v.y) && isfinite (v.z);}
static vector3 v3_sub (vector3 a, vector3 b) {return (vector3) {a.x - b.x, a.y - b.y, a.z - b.z};}
static vector3 v3_scale (vector3 a, float s) {return (vector3) {a.x * s, a.y * s, a.z * s};}
static vector3 v3_cross (vector3 a, vector3 b) {
    return (vector3) {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static float v3_dot (vector3 a, vector3 b) {return a.x * b.x + a.y * b.y + a.z * b.z;}
static float v3_len_sq (vector3 a) {return v3_dot (a, a);}
static bool v3_unit (vector3 in, vector3 *out) {
    if (!v3_finite (in)) { return false; }
    float len_sq = v3_len_sq (in);
    if (!(len_sq > 1e-20f) || !isfinite (len_sq)) { return false; }
    float inv = 1.0f / sqrtf (len_sq);
    *out = v3_scale (in, inv);
    return v3_finite (*out);
}
/* normalize + reproject tangent against unit normal; t may be replaced
 * with any stable perpendicular if its projected component vanishes. */
static bool contact_frame (vector3 n_in, vector3 t_in, vector3 *n_out, vector3 *t_out) {
    if (!v3_unit (n_in, n_out)) { return false; }
    if (!v3_finite (t_in)) { return false; }
    vector3 t = v3_sub (t_in, v3_scale (*n_out, v3_dot (t_in, *n_out)));
    if (v3_len_sq (t) < 1e-12f) {
        /* choose a stable perpendicular axis */
        vector3 axis = (fabsf ((*n_out).x) < 0.8f) ? (vector3) {1,0,0} : (vector3) {0,1,0};
        t = v3_sub (axis, v3_scale (*n_out, v3_dot (axis, *n_out)));
    }
    return v3_unit (t, t_out);
}

bool mpe_warm_start_restore_tangents (vector3 n_old, vector3 t1_old,
                                      float p1_old, float p2_old,
                                      vector3 n_new, vector3 t1_new,
                                      float damp,
                                      float *p1_new, float *p2_new) {
    if (!p1_new || !p2_new) { return false; }
    *p1_new = 0.0f; *p2_new = 0.0f;
    if (!isfinite (p1_old) || !isfinite (p2_old)) { return false; }
    if (!isfinite (damp)) { return false; }
    if (damp < 0.0f) { damp = 0.0f; } else if (damp > 1.0f) { damp = 1.0f; }
    vector3 no, to1, nn, tn1;
    if (!contact_frame (n_old, t1_old, &no, &to1)) { return false; }
    if (!contact_frame (n_new, t1_new, &nn, &tn1)) { return false; }
    vector3 to2 = v3_cross (no, to1);
    vector3 tn2 = v3_cross (nn, tn1);
    vector3 p_old = vector3_addition (v3_scale (to1, p1_old), v3_scale (to2, p2_old));
    float p1 = v3_dot (p_old, tn1) * damp;
    float p2 = v3_dot (p_old, tn2) * damp;
    if (!isfinite (p1) || !isfinite (p2)) { return false; }
    *p1_new = p1; *p2_new = p2;
    return true;
}

bool mpe_warm_start_clamp_tangent (float *p1, float *p2, float fn, float mu) {
    if (!p1 || !p2) { return false; }
    float a = *p1, b = *p2;
    if (!isfinite (a) || !isfinite (b) || !isfinite (fn) || !isfinite (mu)) {
        *p1 = 0.0f; *p2 = 0.0f; return true;
    }
    if (fn <= 0.0f || mu <= 0.0f) { *p1 = 0.0f; *p2 = 0.0f; return (a != 0.0f || b != 0.0f); }
    float combo = a * a + b * b;
    float radius = mu * fn;
    float r2 = radius * radius;
    if (!(combo > r2) || !isfinite (combo) || !isfinite (r2)) {
        if (isfinite (combo) && combo <= r2) { return false; }
        *p1 = 0.0f; *p2 = 0.0f; return true;
    }
    float scale = radius / sqrtf (combo);
    *p1 = a * scale; *p2 = b * scale; return true;
}
