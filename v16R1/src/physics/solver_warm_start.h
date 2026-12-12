/* solver_warm_start.h — pure warm-start frame restore.
 *
 * Pure helper; part of the physics engine TU set (physics glob).
 * Slice-1 measurement showed the current experimental normal+tangent1
 * warm start does NOT reach 4-8 iterations on a 10-stack, and the
 * current cache stores only one tangent component + one tangent
 * direction. This helper pins the missing pure operation: reproject
 * BOTH tangent impulse components from an old contact frame into a
 * new contact frame, preserving the total in-plane impulse vector,
 * with damping + finite/range safety + optional Coulomb cone.
 *
 * Full integration would require cached normal + tangent1 + tangent2 dirs
 * + accumulated_tangent2 + matching policy + regime testing; none of that
 * is claimed here.
 */
#ifndef solver_warm_start_h
#define solver_warm_start_h
#include <stdbool.h>
#include "../core/math3d.h"

/* Reorient tangent impulse scalars (p1_old,p2_old) from old orthonormal
 * contact frame (n_old,t1_old,t2_old=n_old×t1_old) into new frame
 * (n_new,t1_new,t2_new=n_new×t1_new). `p1_old` is impulse along t1_old,
 * `p2_old` along t2_old. Outputs are scaled by damp (0..1). Returns false
 * and outputs 0 when frames cannot be normalized or inputs are non-finite.
 * n/t1 are re-orthogonalized in-plane; n cannot change which contact
 * normal physically applies, but reprojection keeps t1 orthonormal. */
bool mpe_warm_start_restore_tangents (vector3 n_old, vector3 t1_old,
                                      float p1_old, float p2_old,
                                      vector3 n_new, vector3 t1_new,
                                      float damp,
                                      float *p1_new, float *p2_new);

/* Coulomb disc projection: scale (p1,p2) if p1²+p2² > (mu*fn)².
 * fn<=0 or mu<=0 zeros output; non-finite zeros output. Returns true when
 * projection changed the vector. */
bool mpe_warm_start_clamp_tangent (float *p1, float *p2, float fn, float mu);

#endif /* solver_warm_start_h */
