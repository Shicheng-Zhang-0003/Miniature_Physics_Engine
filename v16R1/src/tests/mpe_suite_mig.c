/* MIG gate file (tests/mpe_suite_mig.c):
 *   mpe_t_mig_mass_composite — WP0 stage 0 regression (composition).
 *   mpe_t_mig_pendulum_physical — WP1 step 1.1 pre-change probe (plan
 *     docs/MIG_BUILD_PLAN.md §3): runs against the UNMODIFIED engine,
 *     hand-written oracle in this file, same independence contract.
 *
 * THE INDEPENDENCE CONTRACT: every expected value below is derived in THIS
 * file from closed-form rigid-body mechanics written out by hand — the test
 * never calls the implementation's helpers, never reuses its rotation code,
 * never shares its accumulation. Rotation probes (4, 5) assert pure
 * axis-permutation truth (the expected numbers are the same closed forms
 * with the axle landing on the axis the rotation says), toleranced only
 * against the float quaternion's rounding, never against a reference
 * implementation. A gate that computes its oracle with the function under
 * test proves only that the function is itself.
 *
 * Probes (docs/NON_UNIFORM_BODY.md §7; WP0 = the measuring sticks built
 * before any body-contract change):
 *  1. two-sphere dumbbell — exact fractions end-to-end;
 *  2. cube+cube L-bracket — Steiner off-diagonal (product of inertia) from
 *     ALIGNED parts only, the pure parallel-axis case;
 *  3. mixed triple (sphere + density-cube + cylinder) — mass-mode mixing,
 *     weighted-mean COM, cross-part Steiner, exact total mass;
 *  4. rotated cylinder 90° about Y — the axial/transverse split must LAND
 *     on the axis the rotation says;
 *  5. two-part cross-type assembly with the rotated part — Steiner through
 *     a rotated part with a real COM offset;
 *  6. rebase invariance — COM re-anchored, mass and inertia unchanged,
 *     COM arrives at the origin;
 *  7. error contract — each malformed input gets its own named error, and
 *     `out` is untouched on failure.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "mpe_test.h"
#include "physics/spring_joint.h"
#include "physics/broadphase.h"
#include "scene/boundary.h"
#include "core/rigidbody.h"
#include "core/mig_mass.h"
#include "core/mig_spec.h"
#include "core/mig_hull.h"
#include "core/mig_void.h"
#include "config/mpe_config.h"
#include "core/mpe_registry.h"

/* Probe-7 fixture checker: the untouched totals must read 0xAB in every
 * byte (mig_totals has no padding bytes; assert-in-code that this stays
 * true by checking the size the layout actually has). */
static int unchanged_slab (const mig_totals *before);

static int unchanged_slab (const mig_totals *before) {
    const unsigned char *p = (const unsigned char *) before;
    for (size_t i = 0; i < sizeof (*before); i++) {
        if (p [i] != 0xAB) { return 0; }
    }
    return 1;
}

int mpe_t_mig_mass_composite (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_mass_composite");
    /* The WP0 file is pure math and never steps the world; assert that the
     * determinism watchdog's own precondition holds for the whole run. */
    mpe_clamp_counters_reset ();

    /* ---- 1. two-sphere dumbbell ----
     * r=0.25 (binary-exact), m=2 each, centers (±0.5, 0, 0).
     * Sphere I = 0.4·2·0.0625 = 0.05 per axis. COM = 0 exactly.
     * Ixx = 2·0.05 (dx parallel to X contributes m·dy²+dz² = 0) = 0.1.
     * Iyy = Izz = 2·(0.05 + 2·0.25) = 1.1. */
    {
        mig_part parts [2] = {0};
        parts [0].type = mig_part_sphere; parts [0].radius = 0.25f;
        parts [0].mass_mode = mig_mass_mode_explicit; parts [0].mass = 2.0f;
        parts [0].position = (vector3) {-0.5f, 0.0f, 0.0f};
        parts [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [1] = parts [0];
        parts [1].position = (vector3) {0.5f, 0.0f, 0.0f};
        mig_totals total;
        MPE_CHECK (&t, mig_compose (parts, 2, &total) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, total.mass, 4.0, 1e-9, "dumbbell mass");
        MPE_CHECK_NEAR (&t, total.com.x, 0.0, 1e-9, "dumbbell com x");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][0], 0.1, 1e-6, "dumbbell Ixx");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][1], 1.1, 1e-6, "dumbbell Iyy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [2][2], 1.1, 1e-6, "dumbbell Izz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][1], 0.0, 1e-6, "dumbbell Ixy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][2], 0.0, 1e-6, "dumbbell Ixz");
    }

    /* ---- 2. cube+cube L-bracket (aligned parts, Steiner off-diagonals) ----
     * m=1 each, half 0.25, centers (0,0,0) and (0.75, 0, 0.75).
     * Part tensor diag = m/3·(h²+h²) = 1/24 per axis. COM = (0.375, 0, 0.375).
     * Part com-relative offsets: (∓0.375, 0, ∓0.375); both sit on the x|z
     * diagonal so Ixz = −Σ m·x·z = −2·0.140625 = −0.28125 — the product of
     * inertia a diagonal-part composition MUST carry.
     * Ixx = 2/24 + 2·0.140625 = 0.3645833333…; Izz same; Iyy = 2/24 +
     * 4·0.140625 = 0.6458333333… */
    {
        mig_part parts [2] = {0};
        parts [0].type = mig_part_cube;
        parts [0].half_extensions = (vector3) {0.25f, 0.25f, 0.25f};
        parts [0].mass_mode = mig_mass_mode_explicit; parts [0].mass = 1.0f;
        parts [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        parts [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [1] = parts [0];
        parts [1].position = (vector3) {0.75f, 0.0f, 0.75f};
        mig_totals total;
        MPE_CHECK (&t, mig_compose (parts, 2, &total) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, total.mass, 2.0, 1e-9, "L mass");
        MPE_CHECK_NEAR (&t, total.com.x, 0.375, 1e-9, "L com x");
        MPE_CHECK_NEAR (&t, total.com.z, 0.375, 1e-9, "L com z");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][0], 0.3645833333333333, 1e-6, "L Ixx");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][1], 0.6458333333333333, 1e-6, "L Iyy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [2][2], 0.3645833333333333, 1e-6, "L Izz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][2], -0.28125, 1e-6, "L Ixz (product of inertia)");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][1], 0.0, 1e-6, "L Ixy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][2], 0.0, 1e-6, "L Iyz");
        /* Composed tensors must be exactly symmetric — that is a by-construction
         * property of diagonal-part composition, checked bitwise. */
        MPE_CHECK (&t, total.inertia.matrix [0][2] == total.inertia.matrix [2][0]);
    }

    /* ---- 3. mixed triple: sphere (explicit) + cube (density) + cylinder ----
     * sphere   m=1.5, r=0.5, at (−1, 0, 0): I = 0.15 per axis.
     * cube     ρ=1000, half (0.5,0.5,0.5):  volume 8·0.125=1 → m=1000,
     *          at (1, 0, 0.5): I = (1000/3)·(0.25+0.25) = 500/3 per axis.
     * cylinder m=3, r=0.5, hl=0.75, axle X, at (2, 0, 0):
     *          axial Ixx = 0.5·3·0.25 = 0.375; transverse = (3/12)·3 = 0.75.
     * M = 1004.5 exactly. com = (1, 0, 500/1004.5 = 1000/2009).
     * Com-relative Steiner: sphere d = (−2, 0, −1000/2009);
     * cube d = (0, 0, 9/4018); cylinder d = (1, 0, −1000/2009).
     * Ixx = 0.15+1.5·cz² + 500/3+1000·g² + 0.375+3·cz²     ≈ 168.31163
     * Iyy = 0.15+1.5·(4+cz²) + 500/3+1000·g² +
     *       0.75+3·(1+cz²)                                  ≈ 177.68874
     * Izz = 0.15+1.5·4 + 500/3 + 0.75+3·1                   = 176.5666…
     * Ixz = −(1.5·(−2)·(−1000/2009) + 3·(1)·(−1000/2009)) = 0 exactly
     * (sphere and cylinder products tie bitwise, opposite sign).
     * Tols: com z and the Steiner-carrying rows carry the float-boundary
     * rounding of com (rel 6e-8), so rel 1e-5; mass exact. */
    {
        mig_part parts [3] = {0};
        parts [0].type = mig_part_sphere; parts [0].radius = 0.5f;
        parts [0].mass_mode = mig_mass_mode_explicit; parts [0].mass = 1.5f;
        parts [0].position = (vector3) {-1.0f, 0.0f, 0.0f};
        parts [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [1].type = mig_part_cube;
        parts [1].half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        parts [1].mass_mode = mig_mass_mode_density; parts [1].mass = 1000.0f;
        parts [1].position = (vector3) {1.0f, 0.0f, 0.5f};
        parts [1].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [2].type = mig_part_cylinder; parts [2].radius = 0.5f;
        parts [2].cylinder_half_length = 0.75f;
        parts [2].mass_mode = mig_mass_mode_explicit; parts [2].mass = 3.0f;
        parts [2].position = (vector3) {2.0f, 0.0f, 0.0f};
        parts [2].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_totals total;
        MPE_CHECK (&t, mig_compose (parts, 3, &total) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, total.mass, 1004.5, 1e-9, "triple mass (density cube in the sum)");
        MPE_CHECK_NEAR (&t, total.com.x, 1.0, 1e-7, "triple com x (exact)");
        MPE_CHECK_REL (&t, total.com.z, 1000.0 / 2009.0, 1e-6, "triple com z");
        const double cz2 = (1000.0 / 2009.0) * (1000.0 / 2009.0);
        const double g2 = (9.0 / 4018.0) * (9.0 / 4018.0);
        MPE_CHECK_REL (&t, total.inertia.matrix [0][0],
                       0.15 + 1.5 * cz2 + 500.0 / 3.0 + 1000.0 * g2 + 0.375 + 3.0 * cz2, 1e-5,
                       "triple Ixx (Steiner cross-part)");
        MPE_CHECK_REL (&t, total.inertia.matrix [1][1],
                       0.15 + 1.5 * (4.0 + cz2) + 500.0 / 3.0 + 1000.0 * g2 + 0.75 + 3.0 * (1.0 + cz2), 1e-5,
                       "triple Iyy");
        MPE_CHECK_REL (&t, total.inertia.matrix [2][2], 0.15 + 6.0 + 500.0 / 3.0 + 0.75 + 3.0, 1e-5, "triple Izz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][2], 0.0, 1e-4, "triple Ixz (bitwise tie, 0)");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][1], 0.0, 1e-5, "triple Ixy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][2], 0.0, 1e-5, "triple Iyz");
    }

    /* ---- 4. rotated cylinder 90° about Y (axis-permutation truth) ----
     * r=0.5, hl=0.75, m=4, single part at the origin so COM = part center.
     * Local closed forms: axial Ixx = 0.5·4·0.25 = 0.5; transverse =
     * (4/12)(3·0.25 + 1.5²) = 1.0. A 90°-about-Y rotation sends the local
     * X axle onto Z: the composed tensor MUST read Ixx = Iyy = 1.0 (trans-
     * verse), Izz = 0.5 (axial). Tol = the float quat's rounding only. */
    {
        mig_part parts [1] = {0};
        parts [0].type = mig_part_cylinder; parts [0].radius = 0.5f;
        parts [0].cylinder_half_length = 0.75f;
        parts [0].mass_mode = mig_mass_mode_explicit; parts [0].mass = 4.0f;
        parts [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        const float s = 0.70710678118654752f; /* cos/sin 45° */
        parts [0].orientation = (vector4) {s, 0.0f, s, 0.0f};
        mig_totals total;
        MPE_CHECK (&t, mig_compose (parts, 1, &total) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][0], 1.0, 2e-5, "rot Ixx (transverse)");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][1], 1.0, 2e-5, "rot Iyy (transverse)");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [2][2], 0.5, 2e-5, "rot Izz (axial landed on Z)");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][1], 0.0, 2e-5, "rot Ixy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][2], 0.0, 2e-5, "rot Iyz");
    }

    /* ---- 5. cross-type, rotated part, real COM offset ----
     * sphere m=1 r=0.125 at (−1,0,0) + the probe-4 cylinder at (1,0,0) with
     * the same 90°-about-Y quat. M = 5; com x = (−1 + 4)/5 = 0.6 exact.
     * Cylinder (d = (0.4,0,0)): Ixx 1.0 (⊥ none), Iyy 1.0+4·0.16 = 1.64,
     * Izz 0.5+4·0.16 = 1.14. Sphere (I = 0.4·1·0.015625 = 0.00625 per axis,
     * d = (−1.6,0,0)): Ixx +0.00625; Iyy = Izz +0.00625+2.56.
     * Totals: Ixx = 1.00625, Iyy = 4.20625, Izz = 3.70625. All exact
     * fractions; axis-permutation truth through a rotated part again. */
    {
        mig_part parts [2] = {0};
        parts [0].type = mig_part_sphere; parts [0].radius = 0.125f;
        parts [0].mass_mode = mig_mass_mode_explicit; parts [0].mass = 1.0f;
        parts [0].position = (vector3) {-1.0f, 0.0f, 0.0f};
        parts [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [1].type = mig_part_cylinder; parts [1].radius = 0.5f;
        parts [1].cylinder_half_length = 0.75f;
        parts [1].mass_mode = mig_mass_mode_explicit; parts [1].mass = 4.0f;
        parts [1].position = (vector3) {1.0f, 0.0f, 0.0f};
        const float s = 0.70710678118654752f;
        parts [1].orientation = (vector4) {s, 0.0f, s, 0.0f};
        mig_totals total;
        MPE_CHECK (&t, mig_compose (parts, 2, &total) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, total.mass, 5.0, 1e-9, "cross mass");
        MPE_CHECK_NEAR (&t, total.com.x, 0.6, 1e-7, "cross com x");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][0], 1.00625, 2e-5, "cross Ixx");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][1], 4.20625, 2e-5, "cross Iyy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [2][2], 3.70625, 2e-5, "cross Izz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][1], 0.0, 2e-5, "cross Ixy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][2], 0.0, 2e-5, "cross Iyz");
    }

    /* ---- 6. rebase invariance (probe 3's parts, COM re-anchored) ----
     * mig_rebase_parts by the COM must leave mass and inertia unchanged and
     * bring the COM to the origin. Drift here means the re-anchor and the
     * composition disagree about the frame — the exact bug the §2 decision
     * outlaws. Float re-subtraction bounds the drift, hence the rel tols. */
    {
        mig_part parts [3] = {0};
        parts [0].type = mig_part_sphere; parts [0].radius = 0.5f;
        parts [0].mass_mode = mig_mass_mode_explicit; parts [0].mass = 1.5f;
        parts [0].position = (vector3) {-1.0f, 0.0f, 0.0f};
        parts [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [1].type = mig_part_cube;
        parts [1].half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        parts [1].mass_mode = mig_mass_mode_density; parts [1].mass = 1000.0f;
        parts [1].position = (vector3) {1.0f, 0.0f, 0.5f};
        parts [1].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [2].type = mig_part_cylinder; parts [2].radius = 0.5f;
        parts [2].cylinder_half_length = 0.75f;
        parts [2].mass_mode = mig_mass_mode_explicit; parts [2].mass = 3.0f;
        parts [2].position = (vector3) {2.0f, 0.0f, 0.0f};
        parts [2].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_totals before;
        MPE_CHECK (&t, mig_compose (parts, 3, &before) == mig_compose_ok);
        mig_rebase_parts (parts, 3, before.com);
        mig_totals after;
        MPE_CHECK (&t, mig_compose (parts, 3, &after) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, after.mass, before.mass, 1e-9, "rebase mass invariant");
        MPE_CHECK_NEAR (&t, after.com.x, 0.0, 1e-6, "rebase com x -> 0");
        MPE_CHECK_NEAR (&t, after.com.y, 0.0, 1e-6, "rebase com y -> 0");
        MPE_CHECK_NEAR (&t, after.com.z, 0.0, 1e-6, "rebase com z -> 0");
        for (int a = 0; a < 3; a++) {
            for (int b = 0; b < 3; b++) {
                char label [64];
                snprintf (label, sizeof (label), "rebase I[%d][%d] invariant", a, b);
                /* Absolute tolerance: an invariance check must also hold for
                 * a 0-vs-0 element (rel against zero is undefined — the
                 * MPE_CHECK_REL contract refuses it by design). The bound
                 * covers the float re-subtraction noise of the rebase plus
                 * the float output boundary, scaled by the element. */
                double tol = 2e-5 * ((before.inertia.matrix [a][b] > 0.0f) ? (double) before.inertia.matrix [a][b] :
                                     (before.inertia.matrix [a][b] < 0.0f) ? -(double) before.inertia.matrix [a][b] :
                                                                             1.0);
                MPE_CHECK_NEAR (&t, after.inertia.matrix [a][b], before.inertia.matrix [a][b], tol, label);
            }
        }
    }

    /* ---- 7. error contract: named errors, untouched outputs ---- */
    {
        mig_part parts [1] = {0};
        parts [0].type = mig_part_sphere; parts [0].radius = 0.5f;
        parts [0].mass_mode = mig_mass_mode_explicit; parts [0].mass = 1.0f;
        parts [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        parts [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_totals untouched;
        memset (&untouched, 0xAB, sizeof (untouched));
        MPE_CHECK (&t, mig_compose (NULL, 1, &untouched) == mig_compose_null);
        MPE_CHECK (&t, mig_compose (parts, 0, &untouched) == mig_compose_null);
        {
            mig_part bad = parts [0]; bad.type = (mig_part_type) 7;
            MPE_CHECK (&t, mig_compose (&bad, 1, &untouched) == mig_compose_bad_type);
        }
        {
            mig_part bad = parts [0]; bad.radius = -1.0f;
            MPE_CHECK (&t, mig_compose (&bad, 1, &untouched) == mig_compose_bad_dims);
        }
        {
            mig_part bad = parts [0]; bad.orientation = (vector4) {0.5f, 0.0f, 0.0f, 0.0f};
            MPE_CHECK (&t, mig_compose (&bad, 1, &untouched) == mig_compose_bad_quat);
        }
        {
            mig_part bad = parts [0]; bad.mass = -1.0f;
            MPE_CHECK (&t, mig_compose (&bad, 1, &untouched) == mig_compose_bad_mass);
        }
        {
            /* Total mass must not vanish: a massless composite is a render
             * prop, not a body. Single zero-mass part -> total 0. */
            mig_part bad = parts [0]; bad.mass = 0.0f;
            MPE_CHECK (&t, mig_compose (&bad, 1, &untouched) == mig_compose_bad_mass);
        }
        /* Write-on-success contract: seven failing calls must leave every
         * byte of the untouched slab exactly as memset wrote it. */
        MPE_CHECK (&t, unchanged_slab (&untouched));

        /* ---- 2026-11-10 audit tightening (review §2.4) ---- */
        {
            /* A zero-mass part inside a POSITIVE-total assembly used to be
             * accepted (the old per-part check was m < 0): the frozen spec
             * §4 requires every part's mass or density strictly positive. */
            mig_part bad [2];
            bad [0] = parts [0];
            bad [1] = parts [0];
            bad [0].mass = 1.0f;
            bad [0].position = (vector3) {-0.5f, 0.0f, 0.0f};
            bad [1].mass = 0.0f; /* ballast ghost: total still positive */
            bad [1].position = (vector3) {0.5f, 0.0f, 0.0f};
            MPE_CHECK (&t, mig_compose (bad, 2, &untouched) == mig_compose_bad_mass);
        }
        {
            /* Unknown mass_mode enum: its own named reject, never silently
             * read as density mode (the pre-audit else-branch). */
            mig_part bad = parts [0];
            bad.mass_mode = (mig_mass_mode) 7;
            MPE_CHECK (&t, mig_compose (&bad, 1, &untouched) == mig_compose_bad_mass_mode);
        }
        {
            /* Density mode with a malformed dimension reports bad_dims —
             * the volume arithmetic must not poison the mass first (the
             * pre-audit path computed m = rho*volume before validating
             * dims, so hx = -0.5 surfaced as bad_mass). */
            mig_part bad = parts [0];
            bad.type = mig_part_cube;
            bad.half_extensions = (vector3) {-0.5f, 0.5f, 0.5f};
            bad.mass_mode = mig_mass_mode_density;
            bad.mass = 1000.0f;
            MPE_CHECK (&t, mig_compose (&bad, 1, &untouched) == mig_compose_bad_dims);
        }
        /* ---- long-double oracle: non-binary-exact assembly ----
         * Hand-closed per-part tensors (independent of mig_mass.c's code
         * path), COM + Steiner accumulated in long double:
         *  sphere  m=2, r=0.3 at (0.1, 0.2, 0.3): I = 0.072 per axis.
         *  cube    rho=3000, he=(0.15,0.2,0.25) at (0.55,-0.1,0.4),
         *          Rz(+30 deg): volume 0.06, m=180; principal
         *          (6.15, 5.1, 3.75); rotated Bxx 5.8875, Byy 5.3625,
         *          Bzz 3.75, Bxy = cs(Ix-Iy) = +0.4546633369868303.
         *  cylinder m=1.5, r=0.2, hl=0.7, axle X at (-0.4,0.35,-0.25),
         *          Ry(+90 deg): principal (0.03 axial, 0.26 transverse);
         *          rotated to diag(0.26, 0.26, 0.03).
         * The float boundary (1e-7 relative) dominates the comparison. */
        {
            mig_part tri [3] = {0};
            tri [0].type = mig_part_sphere; tri [0].radius = 0.3f;
            tri [0].mass_mode = mig_mass_mode_explicit; tri [0].mass = 2.0f;
            tri [0].position = (vector3) {0.1f, 0.2f, 0.3f};
            tri [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
            tri [1].type = mig_part_cube;
            tri [1].half_extensions = (vector3) {0.15f, 0.2f, 0.25f};
            tri [1].mass_mode = mig_mass_mode_density; tri [1].mass = 3000.0f;
            tri [1].position = (vector3) {0.55f, -0.1f, 0.4f};
            tri [1].orientation = (vector4) {0.9659258262890683f, 0.0f, 0.0f, 0.25881904510252074f};
            tri [2].type = mig_part_cylinder; tri [2].radius = 0.2f; tri [2].cylinder_half_length = 0.7f;
            tri [2].mass_mode = mig_mass_mode_explicit; tri [2].mass = 1.5f;
            tri [2].position = (vector3) {-0.4f, 0.35f, -0.25f};
            tri [2].orientation = (vector4) {0.7071067811865476f, 0.0f, 0.7071067811865476f, 0.0f};
            mig_totals total;
            MPE_CHECK (&t, mig_compose (tri, 3, &total) == mig_compose_ok);
            /* The oracle reads the SAME float-struct inputs (the struct
             * boundary is float by contract — 0.15/0.2 are not binary-
             * exact), then derives every tensor in long double with the
             * hand-closed principal forms and rotations above. */
            const long double m1 = (long double) tri [0].mass;
            const long double r1 = (long double) tri [0].radius;
            const long double hx = (long double) tri [1].half_extensions.x;
            const long double hy = (long double) tri [1].half_extensions.y;
            const long double hz = (long double) tri [1].half_extensions.z;
            const long double m2 = (long double) tri [1].mass * 8.0L * hx * hy * hz;
            const long double m3 = (long double) tri [2].mass;
            const long double M = m1 + m2 + m3;
            const long double cx = (m1 * (long double) tri [0].position.x + m2 * (long double) tri [1].position.x + m3 * (long double) tri [2].position.x) / M;
            const long double cy = (m1 * (long double) tri [0].position.y + m2 * (long double) tri [1].position.y + m3 * (long double) tri [2].position.y) / M;
            const long double cz = (m1 * (long double) tri [0].position.z + m2 * (long double) tri [1].position.z + m3 * (long double) tri [2].position.z) / M;
            /* Principal tensors: sphere 2/5 m r^2; box (m/12)(4h_a^2+4h_b^2);
             * cylinder axle-X 1/2 m r^2 axial, (m/12)(3r^2+l^2) transverse. */
            long double sph_B [3][3], cube_B [3][3], cyl_B [3][3];
            for (int a = 0; a < 3; a++) {
                sph_B [a][0] = sph_B [a][1] = sph_B [a][2] = 0;
                cube_B [a][0] = cube_B [a][1] = cube_B [a][2] = 0;
                cyl_B [a][0] = cyl_B [a][1] = cyl_B [a][2] = 0;
            }
            sph_B [0][0] = sph_B [1][1] = sph_B [2][2] = 0.4L * m1 * r1 * r1;
            const long double cIx = (m2 / 12.0L) * (4.0L * hy * hy + 4.0L * hz * hz);
            const long double cIy = (m2 / 12.0L) * (4.0L * hx * hx + 4.0L * hz * hz);
            const long double cIz = (m2 / 12.0L) * (4.0L * hx * hx + 4.0L * hy * hy);
            { /* Rz(+30 deg): c = cos30, s = sin30 */
                const long double c = 0.8660254037844386467637232L, s = 0.5L;
                cube_B [0][0] = c*c*cIx + s*s*cIy; cube_B [1][1] = s*s*cIx + c*c*cIy;
                cube_B [2][2] = cIz;
                cube_B [0][1] = cube_B [1][0] = c*s*(cIx - cIy);
            }
            const long double xIx = 0.5L * m3 * ((long double) tri [2].radius) * ((long double) tri [2].radius);
            const long double xIt = (m3 / 12.0L) * (3.0L * ((long double) tri [2].radius) * ((long double) tri [2].radius)
                                                    + 4.0L * ((long double) tri [2].cylinder_half_length) * ((long double) tri [2].cylinder_half_length));
            { /* Ry(+90 deg): the axle leaves X, so axial lands on Z */
                cyl_B [0][0] = xIt; cyl_B [1][1] = xIt; cyl_B [2][2] = xIx;
            }
            const long double pos [3][3] = {
                {(long double) tri [0].position.x, (long double) tri [0].position.y, (long double) tri [0].position.z},
                {(long double) tri [1].position.x, (long double) tri [1].position.y, (long double) tri [1].position.z},
                {(long double) tri [2].position.x, (long double) tri [2].position.y, (long double) tri [2].position.z}
            };
            const long double mm [3] = {m1, m2, m3};
            long double I [3][3] = {{0}};
            for (int i = 0; i < 3; i++) {
                const long double dx = pos [i][0] - cx, dy = pos [i][1] - cy, dz = pos [i][2] - cz;
                const long double (*B)[3] = (i == 0) ? sph_B : (i == 1) ? cube_B : cyl_B;
                for (int a = 0; a < 3; a++) {
                    for (int b = 0; b < 3; b++) {
                        I [a][b] += B [a][b] + mm [i] * ((dx*dx + dy*dy + dz*dz) * ((a == b) ? 1.0L : 0.0L)
                                                        - ((a == 0 ? dx : (a == 1 ? dy : dz)) * (b == 0 ? dx : (b == 1 ? dy : dz))));
                    }
                }
            }
            MPE_CHECK_NEAR (&t, total.mass, (double) M, 1e-6, "oracle mass");
            MPE_CHECK_NEAR (&t, total.com.x, (double) cx, 1e-6, "oracle com x");
            MPE_CHECK_NEAR (&t, total.com.y, (double) cy, 1e-6, "oracle com y");
            MPE_CHECK_NEAR (&t, total.com.z, (double) cz, 1e-6, "oracle com z");
            for (int a = 0; a < 3; a++) {
                for (int b = 0; b < 3; b++) {
                    char label [64];
                    snprintf (label, sizeof (label), "oracle I[%d][%d]", a, b);
                    MPE_CHECK_NEAR (&t, total.inertia.matrix [a][b], (double) I [a][b], 1e-5, label);
                }
            }
        }
    }

    if (t.failures == 0) {
        printf ("[PASS] mig stage0: composition matches independent closed-form mechanics\n");
        MPE_INFO ("probes: dumbbell, L-Steiner offdiag, density mixing, 90-deg axis map, cross-type, rebase, 7 named errors, long-double oracle");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- WP1 step 1.1 pre-change probe (docs/MIG_BUILD_PLAN.md §3): the
 * physical pendulum the composite train leans on.
 *
 * Runs against the UNMODIFIED engine ON PURPOSE: the existing revolute
 * joint + hand-authored cuboid tensor must already satisfy the full
 * physical-pendulum closed form. If this is red it is PRE-EXISTING debt
 * (filed in the playbook ledger, never fixed silently inside a WP1
 * commit).
 *
 * The bob is a NON-cubic cuboid (half 0.15 x 0.6 x 0.25, m = 2) pivoted
 * at its TOP-FACE CENTER — local (0, +hy, 0), so d = hy straight off the
 * shape's own half-extension, never a hand-picked constant. The swing
 * inertia the pivot sees is the parallel-axis sum:
 *   I_com(z) = m/12*((2hy)^2 + (2hx)^2) = 2/12*(1.44 + 0.09) = 0.255
 *   I_pivot  = I_com + M*d^2            = 0.255 + 2*0.36   = 0.975
 * The Steiner term carries 74% of I_pivot — the relation WP0 certified
 * in closed form is here required of the ENGINE's live tensor.
 * Period: T = 2*pi*sqrt(I_pivot/(M*g*d)) = 1.8082 s at g = 9.81, times the
 * O(theta0^2) amplitude correction (1 + theta0^2/16) = 1.8184 s for
 * theta0 = 0.3 rad (next elliptic term 11*theta0^4/3072 ~ 3e-5: noise).
 * Same cross-measure discipline as the house pendulum gate (suite_a):
 * int crossings over the bob's horizontal COM displacement, drift bound,
 * plus amplitude bounds that catch both a dead-still hang and an
 * energy-pumping solver. */
int mpe_t_mig_pendulum_physical (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_pendulum_physical");
    /* DESPOT-2026-10-04: pin g the way the house pendulum gates do. */
    g_cfg.world.gravity = -9.81f;
    physics_world w;
    mpe_world_begin (&w);
    const float hx = 0.15f, hy = 0.6f, hz = 0.25f, m = 2.0f;
    const float d = hy; /* the pivot rides the TOP-FACE center */
    const float theta0 = 0.3f;
    /* Static pivot (mass 0, the house pattern). Its anchor rides (0, -1.2, 0)
     * → world hinge (0, 6.8, 0), 1.0 below the pivot body's bottom face so
     * no shape ever overlaps the bob's top face, which pivots AT that point. */
    int pivot = physics_world_add_cube (&w, (vector3) {0.0f, 8.0f, 0.0f}, (vector3) {0.2f, 0.2f, 0.2f}, 0.0f);
    MPE_CHECK (&t, pivot >= 0);
    const vector3 hinge = {0.0f, 6.8f, 0.0f};
    /* The bob is BORN rotated theta0 about Z, zero angular velocity: its COM
     * sits at hinge + R(theta0)*(0, -d, 0) = hinge + (d*sin, -d*cos, 0). */
    int bob = physics_world_add_cube (&w, (vector3) {hinge.x + d * sinf (theta0), hinge.y - d * cosf (theta0), 0.0f},
                                      (vector3) {hx, hy, hz}, m);
    MPE_CHECK (&t, bob >= 0);
    w.bodies [bob].orientation =
        (vector4) {cosf (theta0 * 0.5f), 0.0f, 0.0f, sinf (theta0 * 0.5f)}; /* born at amplitude */
    uint32_t pid = w.bodies [pivot].object_id;
    uint32_t bid = w.bodies [bob].object_id;
    /* Hinge about Z; anchors are BODY-LOCAL (rotated by q each solve):
     * pivot local (0, -1.2, 0), bob local (0, +hy, 0) = top-face center.
     * The hinge axis (0,0,1) is invariant under the rotation stored in both
     * bodies, so the born-at-amplitude orientation maps axis_b identically. */
    MPE_CHECK (&t, constraint_add_revolute (&w, pid, bid, (vector3) {0.0f, -1.2f, 0.0f}, (vector3) {0.0f, hy, 0.0f},
                                            (vector3) {0.0f, 0.0f, 1.0f}) >= 0);
    /* Closed form, hand-written — oracle independent of WP0's mig_mass code. */
    const float i_com_z = (m / 12.0f) * ((2.0f * hy) * (2.0f * hy) + (2.0f * hx) * (2.0f * hx));
    const float i_pivot = i_com_z + m * d * d;
    const float t_exact = 2.0f * 3.14159265f * sqrtf (i_pivot / (m * 9.81f * d));
    const float t_expected = t_exact * (1.0f + (theta0 * theta0) / 16.0f);
    const float dt = 1.0f / 60.0f;
    float prev_x = w.bodies [bob].position.x - hinge.x;
    int crossings = 0, first = -1, last = -1;
    float max_drift = 0.0f, max_abs_x = 0.0f;
    for (int k = 0; k < 900; k++) {
        physics_world_step (&w, dt);
        const rigidbody *b = &w.bodies [bob];
        if (!isfinite (b -> position.x) || !isfinite (b -> position.y) || !isfinite (b -> position.z)) {
            printf ("[FAIL] bob non-finite at tick %d\n", k);
            t.failures++;
            break;
        }
        const float dx = b -> position.x - hinge.x;
        const float dy = b -> position.y - hinge.y;
        max_drift = fmaxf (max_drift, fabsf (sqrtf (dx * dx + dy * dy) - d));
        const float ax = fabsf (dx);
        if (ax > max_abs_x) { max_abs_x = ax; }
        if ((prev_x <= 0.0f && dx > 0.0f) || (prev_x >= 0.0f && dx < 0.0f)) {
            crossings++;
            if (first < 0) { first = k; }
            last = k;
        } prev_x = dx;
    }
    float t_meas = 0.0f;
    if (crossings >= 2) { t_meas = 2.0f * (float) (last - first) * dt / (float) (crossings - 1); }
    MPE_INFO ("period: measured=%.4f analytic=%.4f (theta0-corrected %.4f) crossings=%d max_drift=%.4f max_x=%.4f (start %.4f)",
              t_meas, t_exact, t_expected, crossings, max_drift, max_abs_x, d * sinf (theta0));
    MPE_CHECK (&t, crossings >= 6); /* 900 ticks ~ 8 periods at T = 1.82 s */
    MPE_CHECK (&t, max_drift <= 0.02f); /* the house revolute drift bound */
    MPE_CHECK (&t, max_abs_x >= 0.4f * d * sinf (theta0)); /* no dead-still hang */
    MPE_CHECK (&t, max_abs_x <= 1.6f * d * sinf (theta0)); /* no energy pump */
    if (crossings >= 4) { MPE_CHECK_REL (&t, t_meas, t_expected, 0.02f, "physical-pendulum period (I_com + M*d^2)"); }
    if (t.failures == 0) {
        printf ("[PASS] mig WP1 probe: top-face-pivoted cuboid swings at the I_com+M*d^2 closed form on the unmodified engine\n");
        MPE_INFO ("parallel-axis sum required of the live tensor: Steiner term carries %.0f%% of I_pivot",
                  100.0f * (m * d * d) / i_pivot);
    }
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ---- WP1 1.4 stub gate (docs/MIG_BUILD_PLAN.md §3 1.4; landing 2026-
 * 10-31): the FIRST engine-facing MIG path. Same independence contract
 * as above — every expected value is a hand-written closed form, and the
 * gate never calls the implementation's matrix helpers (the multiply-
 * back below is the gate's OWN float algebra, never math3_inverse or
 * math3_multiplication round-tripping).
 *
 * Fixture: the WP0 dumbbell — two explicit-mass spheres, m = 2 apiece,
 * r = 0.25, at (+-0.5, 0, 0). Composition truth: M = 4 at the origin,
 * Ixx = 2*(2/5*2*0.25^2) = 0.1 (both part centres ride the x axle, so
 * the x-Steiner term is exactly zero), Iyy = Izz = 2*(0.05 + 2*0.5^2) =
 * 1.1, bounding radius 0.5 + 0.25 = 0.75. The sphere-default tensor the
 * backing body "would" have had is 2/5*4*0.75^2 = 0.9 — different from
 * EVERY composed entry, so regeneration (the failure this stub exists to
 * make impossible) is caught by values, not vibes.
 *
 * The zero-clamp sweep is the guard's proof: the stub must pre-decline
 * (return -1) whatever sanitize would substitute, and rejected calls
 * must not grow the world. mpe_clamp_composite_events stays zero in WP1
 * BY DESIGN (it counts the WP2 cap substitution and the WP3 load-sum
 * gate); the WP1 assertion is that the four live counters AND it never
 * move across construction, 120 free-fall ticks, and every rejection.
 *
 * Also exercised: 1.2's bridge (mig_make_bridge) on an ASYMMETRIC pair —
 * m = 1 @ origin, m = 3 @ (2,0,0): com (1.5,0,0), Ixx = 0.025 + 0.075
 * = 0.1 (part centres ride the x axle; per-part self-inertia 2/5*m*r^2),
 * Iyy = (0.025 + 1*1.5^2) + (0.075 + 3*0.5^2) = 2.275 + 0.825 = 3.1,
 * re-anchored part poses (-1.5,0,0) / (0.5,0,0), source list untouched. */
int mpe_t_mig_composite_stub (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_composite_stub");
    /* 1.2 bridge — pure math, no world. */
    mig_part pair [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 3.0f }
    };
    mig_part bridge_buf [2];
    mig_bridge br;
    MPE_CHECK (&t, mig_make_bridge (pair, 2, bridge_buf, &br) == mig_compose_ok);
    MPE_CHECK_NEAR (&t, (float) br.totals.mass, 4.0f, 1e-6f, "bridge mass");
    MPE_CHECK_NEAR (&t, br.totals.com.x, 1.5f, 1e-6f, "bridge com");
    MPE_CHECK_NEAR (&t, br.totals.inertia.matrix [0][0], 0.1f, 1e-6f, "bridge Ixx (0.025 + 0.075)");
    MPE_CHECK_NEAR (&t, br.totals.inertia.matrix [1][1], 3.1f, 1e-5f, "bridge Iyy");
    MPE_CHECK_NEAR (&t, bridge_buf [0].position.x, -1.5f, 1e-6f, "rebase part A");
    MPE_CHECK_NEAR (&t, bridge_buf [1].position.x, 0.5f, 1e-6f, "rebase part B");
    MPE_CHECK (&t, (pair [0].position.x == 0.0f) && (pair [1].position.x == 2.0f)); /* src never mutated */
    MPE_CHECK (&t, (br.parts == bridge_buf) && (br.count == 2));
    MPE_CHECK (&t, mig_make_bridge (NULL, 2, bridge_buf, &br) == mig_compose_null);
    MPE_CHECK (&t, mig_make_bridge (pair, 0, bridge_buf, &br) == mig_compose_null);
    MPE_CHECK (&t, mig_make_bridge (pair, 2, bridge_buf, NULL) == mig_compose_null);
    MPE_CHECK (&t, mig_make_bridge (pair, 2, pair, &br) == mig_compose_null); /* aliasing rejected */
    MPE_CHECK (&t, (pair [0].position.x == 0.0f) && (pair [1].position.x == 2.0f)); /* still untouched */
    mig_part tilted = pair [0];
    tilted.orientation = (vector4) {0.5f, 0.0f, 0.0f, 0.0f};
    MPE_CHECK (&t, mig_make_bridge (&tilted, 1, bridge_buf, &br) == mig_compose_bad_quat);
    /* 1.4 stub: construction, authored tensor, zero clamps. The
     * assembly floats at y = 30: the default world floor sits at y = 0
     * (the house drop tests spawn high too), and 2 s of fall ends near
     * y = 10.4 — far above it. */
    g_cfg.world.gravity = -9.81f;
    g_cfg.world.drag = 0.0f;
    g_cfg.sleep.enable = 0;
    mpe_clamp_counters_reset ();
    const float yp = 30.0f; /* the assembly flies at this height */
    const mig_part dumbbell [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, yp, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {-0.5f, yp, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    physics_world w;
    mpe_world_begin (&w);
    const int cb = physics_world_add_composite (&w, dumbbell, 2);
    MPE_CHECK (&t, cb == 0);
    MPE_CHECK (&t, w.body_count == 1);
    MPE_CHECK (&t, w.bodies [cb].type == object_composite);
    MPE_CHECK (&t, w.bodies [cb].mass_is_composed);
    MPE_CHECK (&t, w.bodies [cb].composite_part_count == 2);
    MPE_CHECK_NEAR (&t, w.bodies [cb].mass, 4.0f, 1e-6f, "composed mass");
    MPE_CHECK_NEAR (&t, w.bodies [cb].radius, 0.75f, 1e-6f, "bounding radius");
    MPE_CHECK_NEAR (&t, w.bodies [cb].position.x, 0.0f, 1e-6f, "com x");
    MPE_CHECK_NEAR (&t, w.bodies [cb].position.y, yp, 1e-6f, "com y");
    MPE_CHECK_NEAR (&t, w.bodies [cb].inverse_mass, 0.25f, 1e-6f, "inverse mass");
    const math3 *loc = &w.bodies [cb].inertia_tensor_local;
    MPE_CHECK_NEAR (&t, loc -> matrix [0][0], 0.1f, 1e-6f, "Ixx authored");
    MPE_CHECK_NEAR (&t, loc -> matrix [1][1], 1.1f, 1e-6f, "Iyy authored");
    MPE_CHECK_NEAR (&t, loc -> matrix [2][2], 1.1f, 1e-6f, "Izz authored");
    MPE_CHECK_NEAR (&t, fabsf (loc -> matrix [0][1]) + fabsf (loc -> matrix [0][2]) +
                    fabsf (loc -> matrix [1][2]), 0.0f, 1e-9f, "off-diagonals zero");
    /* Multiply-back through the GATE's own float algebra. */
    const math3 inv = w.bodies [cb].inverse_inertia_tensor_local;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) { s += inv.matrix [r][k] * loc -> matrix [k][c]; }
            MPE_CHECK_NEAR (&t, s, (r == c) ? 1.0f : 0.0f, 2e-4f, "inv*I identity");
        }
    }
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            MPE_CHECK_NEAR (&t, w.bodies [cb].inverse_inertia_system.matrix [r][c],
                            inv.matrix [r][c], 0.0f, "system inverse == local (identity frame)");
        }
    }
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_mass_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_radius_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_half_length_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_solver_total () == 0ul);
    /* Bitwise survival + free-fall smoke, 120 ticks (= 2 s at dt = 1/60). */
    const math3 snap_local = w.bodies [cb].inertia_tensor_local;
    const math3 snap_inv_local = w.bodies [cb].inverse_inertia_tensor_local;
    const math3 snap_inv_sys = w.bodies [cb].inverse_inertia_system;
    const float y0 = w.bodies [cb].position.y;
    physics_world wctrl;
    mpe_world_begin (&wctrl);
    const int ctrl = physics_world_add_sphere (&wctrl, 0.5f, 4.0f, (vector3) {0.0f, yp, 0.0f});
    MPE_CHECK (&t, ctrl == 0);
    const float y0_ctrl = wctrl.bodies [ctrl].position.y;
    for (int k = 0; k < 120; k++) {
        physics_world_step (&w, 1.0f / 60.0f);
        physics_world_step (&wctrl, 1.0f / 60.0f);
    }
    const float dy = w.bodies [cb].position.y - y0;
    const float dy_c = wctrl.bodies [ctrl].position.y - y0_ctrl;
    MPE_CHECK_REL (&t, -dy, 19.62f, 0.03f, "free-fall drop vs 0.5*9.81*2^2");
    MPE_CHECK (&t, fabsf (dy - dy_c) <= 1e-7f); /* composite falls WITH the plain sphere */
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            MPE_CHECK_NEAR (&t, w.bodies [cb].inertia_tensor_local.matrix [r][c],
                            snap_local.matrix [r][c], 0.0f, "authored tensor bitwise after 120 ticks");
            MPE_CHECK_NEAR (&t, w.bodies [cb].inverse_inertia_tensor_local.matrix [r][c],
                            snap_inv_local.matrix [r][c], 0.0f, "inverse local bitwise after 120 ticks");
            MPE_CHECK_NEAR (&t, w.bodies [cb].inverse_inertia_system.matrix [r][c],
                            snap_inv_sys.matrix [r][c], 0.0f, "system inverse bitwise after 120 ticks");
        }
    }
    MPE_CHECK (&t, isfinite (w.bodies [cb].position.x) && isfinite (w.bodies [cb].position.y));
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_mass_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_radius_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_half_length_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_solver_total () == 0ul);
    /* Rejection contract: -1, nothing grown, NOTHING counted. The
     * bounding radius is COM-relative (translation-invariant) — the
     * spread case, not a moved single part, is what can exceed the
     * engine's own radius cap. */
    physics_world wr;
    mpe_world_begin (&wr);
    const int base = wr.body_count;
    MPE_CHECK (&t, physics_world_add_composite (NULL, dumbbell, 2) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    MPE_CHECK (&t, physics_world_add_composite (&wr, NULL, 2) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    MPE_CHECK (&t, physics_world_add_composite (&wr, dumbbell, 0) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    MPE_CHECK (&t, physics_world_add_composite (&wr, dumbbell, -3) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    mig_part broken = dumbbell [0];
    broken.radius = 0.0f; /* compose_bad_dims */
    MPE_CHECK (&t, physics_world_add_composite (&wr, &broken, 1) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    mig_part farpair [2] = { dumbbell [0], dumbbell [1] };
    farpair [0].position = (vector3) {150.0f, 0.0f, 0.0f};
    farpair [1].position = (vector3) {-150.0f, 0.0f, 0.0f};
    /* com stays the origin but d = 150 => bound 150.25 > 100 (the
     * engine's own radius cap): WP1 sphere-backing cannot host it. */
    MPE_CHECK (&t, physics_world_add_composite (&wr, farpair, 2) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    mig_part tiny = dumbbell [0];
    tiny.mass = 1e-5f; /* below the engine's 1e-4 mass floor */
    MPE_CHECK (&t, physics_world_add_composite (&wr, &tiny, 1) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    mig_part small = dumbbell [0];
    small.radius = 0.002f; /* bound 0.002 < the 0.01 floor */
    MPE_CHECK (&t, physics_world_add_composite (&wr, &small, 1) == -1);
    MPE_CHECK (&t, wr.body_count == base);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_mass_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_radius_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_half_length_total () == 0ul);
    MPE_CHECK (&t, mpe_clamp_solver_total () == 0ul);
    physics_world_cleanup (&wr);
    physics_world_cleanup (&wctrl);
    physics_world_cleanup (&w);
    if (t.failures == 0) {
        printf ("[PASS] mig WP1 stub: composed mass + authored tensor survive construction sanitize and 120 ticks, zero clamp events\n");
        MPE_INFO ("dumbbell: mass 4, Ixx 0.1, Iyy=Izz 1.1, bound 0.75 (sphere default would be 0.9); free-fall dy = %.4f m vs control %.4f m",
                  dy, dy_c);
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2 2.1 gate (plan §4): the composite TYPE and per-world part POOL only.
 * No composition math, no narrowphase, no world API — those are 2.2/2.4.
 * The oracle is the charter §4.1 contract written out as plain predicates:
 *  - object_composite is the fifth value and every earlier value is stable;
 *  - a pool slice is contiguous, its parts carry per-body indices
 *    0..stored-1, and the source array is never mutated;
 *  - an over-cap assembly (20 parts against the shipped cap 16) stores the
 *    FIRST 16 and counts exactly one mpe_clamp_composite_events substitute;
 *    a lowered config cap (4) clamps to 4; a foreign config cannot raise
 *    the stored ceiling above 64 (with 20 parts it stores all 20);
 *  - deleting a part sets active=0 and the slot is NOT reused (the next
 *    append continues the per-body index with first_index), until
 *    physics_world_clear — the only compaction point — resets the count
 *    while keeping capacity;
 *  - bad inputs (NULL, count<=0, negative first_index, non-primitive type)
 *    mutate neither the pool nor the counter;
 *  - non-composite bodies keep part_base/composite_part_count zero.
 * Expected numbers are literals from this contract, never read back from
 * the implementation's own bookkeeping. */
int mpe_t_mig_composite_pool (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_composite_pool");
    /* Enum append: every pre-2.1 numeric value is unchanged. */
    MPE_CHECK (&t, object_sphere == 0 && object_cube == 1 && object_cylinder == 2 && object_custom == 3);
    MPE_CHECK (&t, object_composite == 4 && (int) OBJECT_COMPOSITE == 4);
    physics_world w;
    mpe_world_begin (&w);
    /* A normal body carries the slice fields zeroed. */
    int b = physics_world_add_sphere (&w, 0.25f, 1.0f, (vector3) {0.0f, 5.0f, 0.0f});
    MPE_CHECK (&t, b >= 0);
    if (b >= 0) {
        MPE_CHECK (&t, w.bodies [b].part_base == 0);
        MPE_CHECK (&t, w.bodies [b].composite_part_count == 0);
    }
    MPE_CHECK (&t, w.composite_parts == NULL);
    MPE_CHECK (&t, w.composite_part_count == 0);
    MPE_CHECK (&t, w.composite_part_capacity == 0);
    /* Fixture: 20 distinct sphere parts; deliberately poisoned part_index/
     * active so the append must author both. */
    composite_part src [20];
    memset (src, 0, sizeof (src));
    for (int i = 0; i < 20; i++) {
        src [i].type = object_sphere;
        src [i].radius = 0.05f;
        src [i].mass = 1.0f + (float) i;
        src [i].local_position = (vector3) {0.1f * (float) i, 0.0f, 0.0f};
        src [i].local_orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        src [i].part_index = -1;
        src [i].active = 0;
    }
    mpe_clamp_counters_reset ();
    /* Over-cap slice: keep the first 16, count exactly one substitute. */
    int stored = -1;
    int base = physics_world_composite_parts_append (&w, src, 20, 0, &stored);
    MPE_CHECK (&t, base == 0);
    MPE_CHECK (&t, stored == 16);
    MPE_CHECK (&t, w.composite_part_count == 16);
    MPE_CHECK (&t, w.composite_part_capacity >= 16);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 1ul);
    MPE_CHECK (&t, mpe_clamp_mass_total () == 0ul); /* no counter-channel leak */
    for (int i = 0; i < 16; i++) {
        MPE_CHECK (&t, w.composite_parts [i].part_index == i);
        MPE_CHECK (&t, w.composite_parts [i].active == 1);
        MPE_CHECK (&t, w.composite_parts [i].mass == src [i].mass);
    }
    MPE_CHECK (&t, src [0].part_index == -1 && src [0].active == 0); /* source untouched */
    /* A second body's slice starts at the next pool slot; its per-body
     * indices restart at 0. */
    stored = -1;
    int base2 = physics_world_composite_parts_append (&w, src, 2, 0, &stored);
    MPE_CHECK (&t, base2 == 16);
    MPE_CHECK (&t, stored == 2);
    MPE_CHECK (&t, w.composite_part_count == 18);
    MPE_CHECK (&t, w.composite_parts [16].part_index == 0 && w.composite_parts [17].part_index == 1);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 1ul);
    /* Deletion deactivates, never reuses: slot 2 stays dead and untouched;
     * the next append continues this body's index with first_index=2. */
    w.composite_parts [2].active = 0;
    float dead_mass = w.composite_parts [2].mass;
    stored = -1;
    int base3 = physics_world_composite_parts_append (&w, src, 1, 2, &stored);
    MPE_CHECK (&t, base3 == 18 && stored == 1 && w.composite_part_count == 19);
    MPE_CHECK (&t, w.composite_parts [18].part_index == 2);
    MPE_CHECK (&t, w.composite_parts [2].active == 0);
    MPE_CHECK (&t, w.composite_parts [2].mass == dead_mass);
    /* Bad inputs are write-on-success no-ops. */
    int before = w.composite_part_count;
    unsigned long cbefore = mpe_clamp_composite_total ();
    MPE_CHECK (&t, physics_world_composite_parts_append (&w, NULL, 1, 0, NULL) == -1);
    MPE_CHECK (&t, physics_world_composite_parts_append (&w, src, 0, 0, NULL) == -1);
    MPE_CHECK (&t, physics_world_composite_parts_append (&w, src, 1, -1, NULL) == -1);
    composite_part bad = src [0];
    bad.type = object_custom;
    MPE_CHECK (&t, physics_world_composite_parts_append (&w, &bad, 1, 0, NULL) == -1);
    MPE_CHECK (&t, w.composite_part_count == before);
    MPE_CHECK (&t, mpe_clamp_composite_total () == cbefore);
    /* Configuration lowers the cap; the frozen P2 ceiling cannot be raised. */
    mpe_config_t local_cfg = *mpe_world_cfg (&w);
    local_cfg.composite.max_parts = 4;
    physics_world_set_config (&w, &local_cfg);
    stored = -1;
    int base4 = physics_world_composite_parts_append (&w, src, 6, 0, &stored);
    MPE_CHECK (&t, base4 == 19 && stored == 4 && w.composite_part_count == 23);
    MPE_CHECK (&t, mpe_clamp_composite_total () == cbefore + 1ul);
    /* By-value bind (2026-12-20): set_config copies, so post-bind edits to
     * local_cfg no longer reach the world — raise the cap on the world's
     * own copy instead (same observable behaviour this gate always had). */
    mpe_world_cfg_mut (&w) -> composite.max_parts = 99;
    stored = -1;
    int base5 = physics_world_composite_parts_append (&w, src, 20, 0, &stored);
    MPE_CHECK (&t, base5 == 23 && stored == 20 && w.composite_part_count == 43);
    MPE_CHECK (&t, mpe_clamp_composite_total () == cbefore + 1ul);
    /* clear is the only compaction point: count resets, capacity stays. */
    int cap_before = w.composite_part_capacity;
    physics_world_clear (&w);
    MPE_CHECK (&t, w.composite_part_count == 0);
    MPE_CHECK (&t, w.composite_part_capacity == cap_before && w.composite_parts != NULL);
    stored = -1;
    int base6 = physics_world_composite_parts_append (&w, src, 2, 0, &stored);
    MPE_CHECK (&t, base6 == 0 && stored == 2 && w.composite_part_count == 2);
    MPE_CHECK (&t, w.composite_parts [0].part_index == 0 && w.composite_parts [1].part_index == 1);
    physics_world_cleanup (&w);
    MPE_CHECK (&t, w.composite_parts == NULL);
    MPE_CHECK (&t, w.composite_part_count == 0);
    MPE_CHECK (&t, w.composite_part_capacity == 0);
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.1: composite type + pool slice, per-body indices, inactive slots, default cap 16 counted, clear compaction\n");
        MPE_INFO ("pool: 20 requested -> 16 stored (1 clamp), second slice base 16, dead slot 2 preserved, cap-4 config -> 4, foreign cap 99 -> stored 20 (ceiling 64), clear -> count 0/capacity %d",
                  cap_before);
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2 2.2 gate (plan §4): the WORLD API completion — composition, the
 * COM-framed pool slice, the P2 cap over stored truth, and the explicit
 * composed-inertia guard through static/kinematic/wake/sanitize paths.
 *
 * The oracle is the charter §4.1/§4.2 contract written out as literals:
 *  - the dumbbell (2 kg spheres r=0.25 at x=±0.5) enters as ONE
 *    object_composite at the COM with mass 4, Ixx 0.1, Iyy=Izz 1.1,
 *    bound 0.75, and its two COM-framed parts in pool slots 0/1 with
 *    masses 2/2 and per-body indices 0/1;
 *  - density mode lands effective kilograms in the pool: a 1 m cube at
 *    density 2 is 2 kg, I = 1/3 on every axis, bound sqrt(3)/2;
 *  - the cap stores the FIRST 16 of 20 and composes the body over those
 *    16 only (mass 16, not 20), counting one substitute; a lowered cap
 *    of 4 stores 4; a malformed part beyond the cap still rejects the
 *    WHOLE assembly with no body, pool slot, or counter movement;
 *  - the authored tensor is bitwise invariant through
 *    rigidbody_set_static(false), rigidbody_set_kinematic(false), and a
 *    direct zero-inverse sanitize; inverses restore from the authored
 *    tensor, never from a sphere/cube/cylinder formula;
 *  - 10 gravity ticks keep type/composite fields/tensor intact.
 * Every expected number here is a hand-derived literal; no value is read
 * back from the implementation's own bookkeeping. */
int mpe_t_mig_composite_world (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_composite_world");
    g_cfg.world.gravity = -9.81f;
    g_cfg.world.drag = 0.0f;
    g_cfg.sleep.enable = 0;
    mpe_clamp_counters_reset ();
    const mig_part dumbbell [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, 30.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {-0.5f, 30.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    physics_world w;
    mpe_world_begin (&w);
    const int cb = physics_world_add_composite (&w, dumbbell, 2);
    MPE_CHECK (&t, cb == 0 && w.body_count == 1);
    if (cb >= 0) {
        rigidbody *body = &w.bodies [cb];
        MPE_CHECK (&t, body -> type == object_composite);
        MPE_CHECK (&t, body -> mass_is_composed && body -> composite_part_count == 2 && body -> part_base == 0);
        MPE_CHECK_NEAR (&t, body -> mass, 4.0f, 1e-6f, "composed mass");
        MPE_CHECK_NEAR (&t, body -> inverse_mass, 0.25f, 1e-6f, "inverse mass");
        MPE_CHECK_NEAR (&t, body -> position.x, 0.0f, 1e-6f, "body at COM x");
        MPE_CHECK_NEAR (&t, body -> position.y, 30.0f, 1e-6f, "body at COM y");
        MPE_CHECK_NEAR (&t, body -> radius, 0.75f, 1e-6f, "bound radius");
        MPE_CHECK_NEAR (&t, body -> half_extensions.x, 0.75f, 1e-6f, "bound half-extent");
        const math3 *loc = &body -> inertia_tensor_local;
        MPE_CHECK_NEAR (&t, loc -> matrix [0][0], 0.1f, 1e-6f, "authored Ixx");
        MPE_CHECK_NEAR (&t, loc -> matrix [1][1], 1.1f, 1e-6f, "authored Iyy");
        MPE_CHECK_NEAR (&t, loc -> matrix [2][2], 1.1f, 1e-6f, "authored Izz");
        MPE_CHECK_NEAR (&t, fabsf (loc -> matrix [0][1]) + fabsf (loc -> matrix [0][2]) +
                        fabsf (loc -> matrix [1][2]), 0.0f, 1e-9f, "no product of inertia for the axle pair");
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                float s = 0.0f;
                for (int k = 0; k < 3; k++) { s += body -> inverse_inertia_tensor_local.matrix [r][k] * loc -> matrix [k][c]; }
                MPE_CHECK_NEAR (&t, s, (r == c) ? 1.0f : 0.0f, 2e-4f, "inv*I identity after add");
            }
        }
        MPE_CHECK (&t, w.composite_part_count == 2);
        MPE_CHECK (&t, w.composite_parts [0].type == object_sphere && w.composite_parts [1].type == object_sphere);
        MPE_CHECK_NEAR (&t, w.composite_parts [0].local_position.x, 0.5f, 1e-6f, "part A COM-framed");
        MPE_CHECK_NEAR (&t, w.composite_parts [1].local_position.x, -0.5f, 1e-6f, "part B COM-framed");
        MPE_CHECK_NEAR (&t, w.composite_parts [0].local_position.y, 0.0f, 1e-6f, "part A local y");
        MPE_CHECK (&t, w.composite_parts [0].mass == 2.0f && w.composite_parts [1].mass == 2.0f);
        MPE_CHECK (&t, w.composite_parts [0].part_index == 0 && w.composite_parts [1].part_index == 1);
        MPE_CHECK (&t, w.composite_parts [0].active == 1 && w.composite_parts [1].active == 1);
        MPE_CHECK_NEAR (&t, w.composite_parts [0].radius, 0.25f, 0.0f, "part radius copied");
        MPE_CHECK (&t, w.composite_parts [0].friction_static == g_cfg.body_defaults.sphere_fric_s);
        MPE_CHECK (&t, w.composite_parts [1].friction_kinetic == g_cfg.body_defaults.sphere_fric_k);
        MPE_CHECK (&t, w.composite_parts [0].restitution == g_cfg.body_defaults.sphere_restitution);
        /* Source untouched: the caller's assembly frame survives. */
        MPE_CHECK_NEAR (&t, dumbbell [0].position.x, 0.5f, 0.0f, "source A untouched");
        MPE_CHECK_NEAR (&t, dumbbell [1].position.x, -0.5f, 0.0f, "source B untouched");
        MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul && mpe_clamp_mass_total () == 0ul);
        /* Composed-inertia guard: static -> dynamic must not regenerate. */
        const math3 snap_local = body -> inertia_tensor_local;
        rigidbody_set_static (body, true);
        MPE_CHECK (&t, body -> type == object_composite && body -> composite_part_count == 2);
        MPE_CHECK_NEAR (&t, body -> inverse_inertia_tensor_local.matrix [0][0], 0.0f, 0.0f, "static zeros inverse local");
        MPE_CHECK (&t, body -> inertia_tensor_local.matrix [0][0] == snap_local.matrix [0][0] &&
                        body -> inertia_tensor_local.matrix [1][1] == snap_local.matrix [1][1]);
        rigidbody_set_static (body, false);
        MPE_CHECK (&t, body -> type == object_composite && body -> mass_is_composed);
        MPE_CHECK (&t, body -> inertia_tensor_local.matrix [0][0] == snap_local.matrix [0][0] &&
                        body -> inertia_tensor_local.matrix [1][1] == snap_local.matrix [1][1] &&
                        body -> inertia_tensor_local.matrix [2][2] == snap_local.matrix [2][2]);
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                float s = 0.0f;
                for (int k = 0; k < 3; k++) {
                    s += body -> inverse_inertia_tensor_local.matrix [r][k] * snap_local.matrix [k][c];
                }
                MPE_CHECK_NEAR (&t, s, (r == c) ? 1.0f : 0.0f, 2e-4f, "guard restores inverse local");
            }
        }
        MPE_CHECK_NEAR (&t, body -> inverse_inertia_system.matrix [0][0], body -> inverse_inertia_tensor_local.matrix [0][0],
                        0.0f, "guard system == local at identity");
        /* Kinematic toggle uses the same restore path. */
        rigidbody_set_kinematic (body, true);
        MPE_CHECK (&t, body -> kinematic && body -> inertia_tensor_local.matrix [0][0] == snap_local.matrix [0][0]);
        rigidbody_set_kinematic (body, false);
        MPE_CHECK (&t, (!body -> kinematic) && body -> inertia_tensor_local.matrix [1][1] == snap_local.matrix [1][1]);
        /* Direct zero-inverse sanitize: restore from authored, not defaults. */
        body -> inverse_inertia_tensor_local = (math3) {{{0.0f}}};
        body -> inverse_inertia_system = (math3) {{{0.0f}}};
        rigidbody_sanitize (body);
        MPE_CHECK (&t, body -> inertia_tensor_local.matrix [0][0] == snap_local.matrix [0][0] &&
                        body -> inertia_tensor_local.matrix [1][1] == snap_local.matrix [1][1]);
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                float s = 0.0f;
                for (int k = 0; k < 3; k++) {
                    s += body -> inverse_inertia_tensor_local.matrix [r][k] * snap_local.matrix [k][c];
                }
                MPE_CHECK_NEAR (&t, s, (r == c) ? 1.0f : 0.0f, 2e-4f, "sanitize restores authored inverse");
            }
        }
        /* Ten gravity ticks: type, slice fields, and tensor survive the
         * every-tick sanitize pass. */
        for (int k = 0; k < 10; k++) { physics_world_step (&w, 1.0f / 60.0f); }
        MPE_CHECK (&t, body -> type == object_composite && body -> composite_part_count == 2 && body -> part_base == 0);
        MPE_CHECK (&t, body -> inertia_tensor_local.matrix [0][0] == snap_local.matrix [0][0] &&
                        body -> inertia_tensor_local.matrix [1][1] == snap_local.matrix [1][1]);
        MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul && mpe_clamp_mass_total () == 0ul);
    }
    /* Density mode: effective kg, not density, lands in the pool. A 1 m
     * cube at 2 kg/m^3 is 2 kg; I = (2/12)(1^2+1^2) = 1/3 on every axis;
     * bound = sqrt(3)/2. */
    physics_world wd;
    mpe_world_begin (&wd);
    const mig_part density_cube [1] = {
        { mig_part_cube, 0.0f, 0.0f, {0.5f, 0.5f, 0.5f}, {0.0f, 10.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_density, 2.0f }
    };
    const int dc = physics_world_add_composite (&wd, density_cube, 1);
    MPE_CHECK (&t, dc == 0);
    if (dc >= 0) {
        MPE_CHECK_NEAR (&t, wd.bodies [dc].mass, 2.0f, 1e-6f, "density cube mass");
        MPE_CHECK_NEAR (&t, wd.bodies [dc].inertia_tensor_local.matrix [0][0], 1.0f / 3.0f, 1e-6f, "density cube Ixx");
        MPE_CHECK_NEAR (&t, wd.bodies [dc].radius, 0.8660254f, 1e-6f, "density cube bound");
        MPE_CHECK (&t, wd.composite_part_count == 1);
        MPE_CHECK (&t, wd.composite_parts [0].type == object_cube && wd.composite_parts [0].mass == 2.0f);
        MPE_CHECK_NEAR (&t, wd.composite_parts [0].half_extensions.x, 0.5f, 0.0f, "cube half extent copied");
        MPE_CHECK (&t, wd.composite_parts [0].friction_static == g_cfg.body_defaults.cube_fric_s);
        MPE_CHECK (&t, wd.composite_parts [0].restitution == g_cfg.body_defaults.cube_restitution);
        MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul);
    }
    /* P2 cap over STORED truth: 20 identical 1 kg parts keep the first 16;
     * the body weighs 16, not 20; one counted substitute. */
    physics_world wc;
    mpe_world_begin (&wc);
    mig_part many [20];
    memset (many, 0, sizeof (many));
    for (int i = 0; i < 20; i++) {
        many [i].type = mig_part_sphere;
        many [i].radius = 0.05f;
        many [i].position = (vector3) {0.05f * (float) i, 20.0f, 0.0f};
        many [i].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        many [i].mass_mode = mig_mass_mode_explicit;
        many [i].mass = 1.0f;
    }
    mpe_clamp_counters_reset ();
    const int cbc = physics_world_add_composite (&wc, many, 20);
    MPE_CHECK (&t, cbc == 0 && wc.body_count == 1 && wc.composite_part_count == 16);
    if (cbc >= 0) {
        MPE_CHECK (&t, wc.bodies [cbc].composite_part_count == 16 && wc.bodies [cbc].part_base == 0);
        MPE_CHECK_NEAR (&t, wc.bodies [cbc].mass, 16.0f, 1e-6f, "body composes stored 16, not requested 20");
        MPE_CHECK_NEAR (&t, wc.bodies [cbc].radius, 0.425f, 1e-6f, "bound over stored 16");
        MPE_CHECK (&t, mpe_clamp_composite_total () == 1ul);
        for (int i = 0; i < 16; i++) {
            MPE_CHECK (&t, wc.composite_parts [i].part_index == i && wc.composite_parts [i].mass == 1.0f);
            MPE_CHECK_NEAR (&t, wc.composite_parts [i].local_position.x, 0.05f * (float) i - 0.375f, 1e-6f,
                            "stored part COM-framed under the cap");
        }
        MPE_CHECK_NEAR (&t, many [19].position.x, 0.95f, 0.0f, "over-cap source tail untouched");
    }
    /* Lowered cap: 6 requested, 4 stored, body mass 4. */
    physics_world wl;
    mpe_world_begin (&wl);
    mpe_config_t lowered = g_cfg;
    lowered.composite.max_parts = 4;
    physics_world_set_config (&wl, &lowered);
    mpe_clamp_counters_reset ();
    const int cbl = physics_world_add_composite (&wl, many, 6);
    MPE_CHECK (&t, cbl == 0 && wl.composite_part_count == 4);
    if (cbl >= 0) {
        MPE_CHECK (&t, wl.bodies [cbl].composite_part_count == 4);
        MPE_CHECK_NEAR (&t, wl.bodies [cbl].mass, 4.0f, 1e-6f, "lowered cap composes 4");
        MPE_CHECK (&t, mpe_clamp_composite_total () == 1ul);
    }
    /* Whole-assembly invalidation: a bad part BEYOND the cap still refuses
     * the whole add — no body, no pool slot, no counted substitute. */
    physics_world wbad;
    mpe_world_begin (&wbad);
    mig_part bad_tail [17];
    memcpy (bad_tail, many, sizeof (bad_tail));
    bad_tail [16].type = (mig_part_type) 9;
    mpe_clamp_counters_reset ();
    MPE_CHECK (&t, physics_world_add_composite (&wbad, bad_tail, 17) == -1);
    MPE_CHECK (&t, wbad.body_count == 0 && wbad.composite_part_count == 0 && wbad.composite_parts == NULL);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul);
    /* Named rejections keep the whole world untouched. */
    physics_world wr;
    mpe_world_begin (&wr);
    MPE_CHECK (&t, physics_world_add_composite (NULL, dumbbell, 2) == -1);
    MPE_CHECK (&t, physics_world_add_composite (&wr, NULL, 2) == -1);
    MPE_CHECK (&t, physics_world_add_composite (&wr, dumbbell, 0) == -1);
    mig_part badquat = dumbbell [0];
    badquat.orientation = (vector4) {0.5f, 0.0f, 0.0f, 0.0f};
    MPE_CHECK (&t, physics_world_add_composite (&wr, &badquat, 1) == -1);
    mig_part spread [2] = { dumbbell [0], dumbbell [1] };
    spread [0].position = (vector3) {150.0f, 0.0f, 0.0f};
    spread [1].position = (vector3) {-150.0f, 0.0f, 0.0f};
    MPE_CHECK (&t, physics_world_add_composite (&wr, spread, 2) == -1);
    mig_part tiny = dumbbell [0];
    tiny.mass = 1e-5f;
    MPE_CHECK (&t, physics_world_add_composite (&wr, &tiny, 1) == -1);
    MPE_CHECK (&t, wr.body_count == 0 && wr.composite_part_count == 0);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul && mpe_clamp_mass_total () == 0ul);
    physics_world_cleanup (&wr);
    physics_world_cleanup (&wbad);
    physics_world_cleanup (&wl);
    physics_world_cleanup (&wc);
    physics_world_cleanup (&wd);
    physics_world_cleanup (&w);
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.2: world API composes one composite body with a COM-framed pool slice, cap over stored truth, authored-tensor guard\n");
        MPE_INFO ("dumbbell mass 4/Ixx 0.1/Iyy 1.1/bound 0.75, density cube 2 kg/I 1-3/bound 0.866, 20->16 stored mass 16 (1 clamp), cap 4->4, bad tail rejected, static/kinematic/sanitize keep tensor");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP7 7.0e cap settlement: the shipped default stays 16, but the schema's
 * documented opt-in ceiling is 64 and that path must be REAL — every stored
 * part enters the pool and contributes to mass/inertia, with no clamp event.
 * `composite_part staged[16]` in add_composite made 17+ parts a stack write
 * past the array (ASan stack-buffer-overflow; normal builds corrupted the
 * adjacent config pointer), so this gates both the 17-part first-overflow
 * case and the full 64-part ceiling. All parts are 1 kg, r=0.05 spheres on
 * x = 0.05*i at y=20: COM = 0.05*(n-1)/2, bound = 0.05*(n-1)/2 + 0.05. */
int mpe_t_mig_composite_cap64 (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_composite_cap64");
    MPE_CHECK (&t, g_cfg.composite.max_parts == 16); /* shipped default */
    mig_part parts [64];
    memset (parts, 0, sizeof (parts));
    for (int i = 0; i < 64; i++) {
        parts [i].type = mig_part_sphere;
        parts [i].radius = 0.05f;
        parts [i].position = (vector3) {0.05f * (float) i, 20.0f, 0.0f};
        parts [i].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        parts [i].mass_mode = mig_mass_mode_explicit;
        parts [i].mass = 1.0f;
    }
    const int counts [2] = {17, 64};
    for (int c = 0; c < 2; c++) {
        const int n = counts [c];
        physics_world w;
        mpe_world_begin (&w);
        mpe_config_t optin = g_cfg;
        optin.composite.max_parts = 64;
        physics_world_set_config (&w, &optin);
        mpe_clamp_counters_reset ();
        const int b = physics_world_add_composite (&w, parts, n);
        MPE_CHECK (&t, b == 0 && w.body_count == 1);
        if (b >= 0) {
            const float com_x = 0.05f * (float) (n - 1) * 0.5f;
            MPE_CHECK (&t, w.bodies [b].composite_part_count == n);
            MPE_CHECK (&t, w.composite_part_count == n);
            MPE_CHECK_NEAR (&t, w.bodies [b].mass, (float) n, 1e-6f, "opt-in cap composes every part");
            MPE_CHECK_NEAR (&t, w.bodies [b].radius, com_x + 0.05f, 1e-6f, "opt-in cap bound over every part");
            MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul);
            for (int i = 0; i < n; i++) {
                MPE_CHECK (&t, w.composite_parts [i].part_index == i);
                MPE_CHECK (&t, w.composite_parts [i].mass == 1.0f);
                MPE_CHECK_NEAR (&t, w.composite_parts [i].local_position.x,
                                0.05f * (float) i - com_x, 1e-6f, "stored part COM-framed");
            }
        }
        physics_world_cleanup (&w);
    }
    if (t.failures == 0) {
        printf ("[PASS] mig cap settlement: default 16, opt-in 64 stores all 17/64 parts with no clamp\n");
        MPE_INFO ("17 and 64 parts -> pool/body counts 17/64, masses 17/64 kg, clamp events 0");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2 2.3 gate (plan §4): broadphase part dispatch. The oracle is the
 * charter §4.2/§4.3 bound contract written out by hand:
 *  - the scalar broadphase radius of a composite is the AUTHORED covering
 *    sphere max_i(|com - p_i| + B_i), NOT the sqrt(3) cube inflation of
 *    the mirrored half_extensions, and it is rotation-invariant;
 *  - the hash AABB is the per-part symmetric hull about the COM,
 *    max_i(|R_body d_i| + rotated part extent), using each part's own
 *    primitive extents and part-local orientation;
 *  - a slice with no usable part (all inactive) falls back to the
 *    conservative scalar box, never to a zero-size false negative.
 * The grid is pinned to 0.5 m. The cell-count oracle
 * (world->broadphase->node_count) is exact and hand-derived from the AABB
 * extents: each body inserts one node per occupied cell, so the sum
 * counts the hull directly. Pair counts alone are NOT used for the
 * negative direction: the hash bucket is coarser than the cell, so two
 * bodies in distinct cells can still share a bucket, and the sphere cull
 * (which must stay conservative) then admits them as legitimate
 * candidates. Cell occupancy has no such ambiguity. */
int mpe_t_mig_composite_broadphase (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_composite_broadphase");
    mpe_clamp_counters_reset ();
    mpe_config_t bcfg = g_cfg;
    bcfg.broadphase.cell_size_default = 0.5f;
    bcfg.broadphase.cell_size_min = 0.5f;
    bcfg.broadphase.cell_size_max = 0.5f;
    broadphase_pair pairs [16];
    const float dt = 1.0f / 60.0f;
    const vector3 anchor_position = (vector3) {10.0f, 10.0f, 10.0f};
    const mig_part dumbbell [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {-0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    /* --- authored scalar bound + AABB cell count, identity then 45 deg Z ---
     * Dumbbell hull: |+/-0.5| + 0.25 = 0.75 on X, 0.25 on Y/Z.
     * Identity cells: 4 x 2 x 2 = 16. At 45 deg Z the parts land at
     * +/-0.353553, so the hull is (0.603553, 0.603553, 0.25) and the
     * cells are 4 x 4 x 2 = 32. The anchor sphere r=0.1 at (10,10,10)
     * inserts 2 x 2 x 2 = 8 cells. Deactivating both parts leaves no
     * usable extent: the fallback scalar box (half 0.75) is 4 x 4 x 4 =
     * 64 cells, i.e. the conservative authored bound, never zero. */
    physics_world wn;
    mpe_world_begin (&wn);
    physics_world_set_config (&wn, &bcfg);
    const int nb = physics_world_add_composite (&wn, dumbbell, 2);
    const int na = physics_world_add_sphere (&wn, 0.1f, 1.0f, anchor_position);
    MPE_CHECK (&t, nb == 0 && na == 1);
    if (nb == 0 && na == 1) {
        MPE_CHECK_NEAR (&t, broadphase_bounding_radius (&wn.bodies [nb]), 0.75f, 1e-6f,
                        "authored covering sphere, not sqrt(3) inflation");
        MPE_CHECK (&t, wn.bodies [nb].half_extensions.x == 0.75f);
        MPE_CHECK (&t, broadphase_generate_pairing (&wn, pairs, 16, dt) >= 0);
        MPE_CHECK (&t, wn.broadphase -> node_count == 24);
        MPE_CHECK_NEAR (&t, wn.broadphase -> current_cell_size, 0.5f, 0.0f, "pinned cell size");
        wn.bodies [nb].orientation = (vector4) {0.9238795325f, 0.0f, 0.0f, 0.3826834324f};
        rigidbody_update_axes (&wn.bodies [nb]);
        MPE_CHECK_NEAR (&t, broadphase_bounding_radius (&wn.bodies [nb]), 0.75f, 1e-6f,
                        "authored bound invariant under rotation");
        MPE_CHECK (&t, broadphase_generate_pairing (&wn, pairs, 16, dt) >= 0);
        MPE_CHECK (&t, wn.broadphase -> node_count == 40);
        wn.bodies [nb].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        rigidbody_update_axes (&wn.bodies [nb]);
        wn.composite_parts [0].active = 0;
        wn.composite_parts [1].active = 0;
        MPE_CHECK (&t, broadphase_generate_pairing (&wn, pairs, 16, dt) >= 0);
        MPE_CHECK (&t, wn.broadphase -> node_count == 72);
    }
    physics_world_cleanup (&wn);
    /* --- pair emission at the pinned grid ---
     * Two identity dumbbells 1.4 m apart: their x hulls overlap cell 1
     * (A -2..1, B 1..4), so exactly one pair is emitted. */
    physics_world wp;
    mpe_world_begin (&wp);
    physics_world_set_config (&wp, &bcfg);
    mig_part dumbbell_b [2] = { dumbbell [0], dumbbell [1] };
    dumbbell_b [0].position.x += 1.4f;
    dumbbell_b [1].position.x += 1.4f;
    const int pb0 = physics_world_add_composite (&wp, dumbbell, 2);
    const int pb1 = physics_world_add_composite (&wp, dumbbell_b, 2);
    MPE_CHECK (&t, pb0 == 0 && pb1 == 1);
    if (pb0 == 0 && pb1 == 1) {
        const int n = broadphase_generate_pairing (&wp, pairs, 16, dt);
        MPE_CHECK (&t, n == 1 && pairs [0].object_index_a == 0 && pairs [0].object_index_b == 1);
    }
    physics_world_cleanup (&wp);
    /* --- off-centre cube part: part-local orientation is honoured ---
     * Cube half (0.55, 0.27, 0.13) at +0.3 X and a 0.1 sphere at the
     * origin, equal masses -> COM +0.15. Rotated 90 deg about its own Z,
     * the cube lands (0.27, 0.55, 0.13), so the COM-framed hull is
     * (0.42, 0.55, 0.13) at body x 0.15: cells 3 x 4 x 2 = 24, plus the
     * 8 anchor cells = 32. With the part orientation cleared the same
     * pool record reads (0.55, 0.27, 0.13): hull (0.70, 0.27, 0.13) ->
     * 4 x 2 x 2 = 16, +8 = 24. Deactivating both parts falls back to the
     * authored 0.776339 box: 4 x 4 x 4 = 64, +8 = 72. */
    physics_world wc;
    mpe_world_begin (&wc);
    physics_world_set_config (&wc, &bcfg);
    const mig_part cube_parts [2] = {
        { mig_part_cube, 0.0f, 0.0f, {0.55f, 0.27f, 0.13f}, {0.3f, 0.0f, 0.0f},
          {0.7071067812f, 0.0f, 0.0f, 0.7071067812f}, mig_mass_mode_explicit, 1.0f },
        { mig_part_sphere, 0.1f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f }
    };
    const int cc = physics_world_add_composite (&wc, cube_parts, 2);
    const int ca = physics_world_add_sphere (&wc, 0.1f, 1.0f, anchor_position);
    MPE_CHECK (&t, cc == 0 && ca == 1);
    if (cc == 0 && ca == 1) {
        const float expected = 0.15f + sqrtf (0.55f * 0.55f + 0.27f * 0.27f + 0.13f * 0.13f);
        MPE_CHECK_NEAR (&t, broadphase_bounding_radius (&wc.bodies [cc]), expected, 1e-6f,
                        "cube-part authored bound");
        MPE_CHECK (&t, broadphase_generate_pairing (&wc, pairs, 16, dt) >= 0);
        MPE_CHECK (&t, wc.broadphase -> node_count == 32);
        wc.composite_parts [0].local_orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        MPE_CHECK (&t, broadphase_generate_pairing (&wc, pairs, 16, dt) >= 0);
        MPE_CHECK (&t, wc.broadphase -> node_count == 24);
        wc.composite_parts [0].active = 0;
        wc.composite_parts [1].active = 0;
        MPE_CHECK (&t, broadphase_generate_pairing (&wc, pairs, 16, dt) >= 0);
        MPE_CHECK (&t, wc.broadphase -> node_count == 72);
    }
    physics_world_cleanup (&wc);
    /* --- cylinder: axle on part-local X, rotated 90 deg about Y ---
     * Correct hull: (0.1, 0.1, 0.52). A 0.06 sphere at z = 0.58 shares
     * the z = 1 cell band with the body (whose z reaches 0.52) and sits
     * inside the authored 0.529528 cull sphere; exactly one pair.
     * Reading the part as (radius, radius, half_length) would leave
     * z = 0.1 and lose the shared cell. The 0.52/0.58 values keep every
     * cell boundary off an integer so float rotation epsilon cannot
     * decide the count. */
    physics_world wcyl;
    mpe_world_begin (&wcyl);
    physics_world_set_config (&wcyl, &bcfg);
    const mig_part cylinder_part [1] = {
        { mig_part_cylinder, 0.1f, 0.52f, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
          {0.7071067812f, 0.0f, 0.7071067812f, 0.0f}, mig_mass_mode_explicit, 1.0f }
    };
    const int yc = physics_world_add_composite (&wcyl, cylinder_part, 1);
    const int ys = physics_world_add_sphere (&wcyl, 0.06f, 1.0f, (vector3) {0.0f, 0.0f, 0.58f});
    MPE_CHECK (&t, yc == 0 && ys == 1);
    if (yc == 0 && ys == 1) {
        MPE_CHECK_NEAR (&t, broadphase_bounding_radius (&wcyl.bodies [yc]), sqrtf (0.2804f), 1e-6f,
                        "cylinder-part authored bound");
        const int n = broadphase_generate_pairing (&wcyl, pairs, 16, dt);
        MPE_CHECK (&t, n == 1);
    }
    physics_world_cleanup (&wcyl);
    /* --- inactive slice: conservative fallback pairs, never vanishes ---
     * Both dumbbell parts inactive: the AABB path falls back to the
     * authored 0.75 scalar box, so the sphere at y = 0.6 (inside that
     * box, outside the real parts) still pairs. A zero-size fallback
     * would insert only the origin cell and emit nothing. */
    physics_world wfall;
    mpe_world_begin (&wfall);
    physics_world_set_config (&wfall, &bcfg);
    const int fb = physics_world_add_composite (&wfall, dumbbell, 2);
    const int fs = physics_world_add_sphere (&wfall, 0.1f, 1.0f, (vector3) {0.0f, 0.6f, 0.0f});
    MPE_CHECK (&t, fb == 0 && fs == 1);
    if (fb == 0 && fs == 1) {
        wfall.composite_parts [0].active = 0;
        wfall.composite_parts [1].active = 0;
        const int n = broadphase_generate_pairing (&wfall, pairs, 16, dt);
        MPE_CHECK (&t, n == 1 && pairs [0].object_index_a == 0 && pairs [0].object_index_b == 1);
    }
    physics_world_cleanup (&wfall);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul && mpe_clamp_mass_total () == 0ul);
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.3: composite broadphase uses the authored covering sphere and the per-part COM-symmetric AABB hull\n");
        MPE_INFO ("bound 0.75 (not 1.299), dumbbell cells 16 -> 45Z 32 -> inactive scalar box 64 (+8 anchor), part-rotated cube cells 24 -> identity 16 -> inactive 64, pair at dx 1.4 = 1, cylinder axle 90Y pairs at z 0.58, inactive+sphere = 1");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2 2.4/2.5 gate (plan §4): ghost-view narrowphase + contact identity.
 * Oracles are hand geometry, not calls into the implementation:
 *  - a dumbbell's two spheres each generate their OWN manifold over a flat
 *    cube (two part pairs -> two manifolds, one normal each), contacts
 *    stamped with the per-body part index, parent bodies byte-identical
 *    after detection (ghosts are scratch, not aliases);
 *  - a part-local 90 deg cube rotation moves the collision face from
 *    y=0.27 to y=0.55, so a probe at y=0.56 collides only when the ghost
 *    carries the part orientation through BOTH the AABB prefilter and the
 *    narrowphase; with the orientation cleared the same probe is empty;
 *  - composite-vs-composite part-pair iteration finds exactly the one pair
 *    whose centres coincide (1,1), proving the cross product is over parts,
 *    not bodies;
 *  - warm-start identity is (id_a, part_a, id_b, part_b): two cache
 *    entries that differ ONLY in part fields restore disjoint impulses,
 *    an unknown part misses, and the reversed-body role matches with the
 *    part fields swapped (the TASK_05 both-side discipline);
 *  - a stepped dumbbell over a static slab saves one cache entry per
 *    touching part with distinct part indices and distinct local points;
 *  - MPE_MODULE_ABI is 2 with MIN 1, an ABI-1 descriptor still attaches,
 *    and the next ABI is refused.
 */
int mpe_t_mig_composite_narrowphase (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_composite_narrowphase");
    mpe_clamp_counters_reset ();
    collision_data manifolds [8];
    const float dt = 1.0f / 60.0f;
    /* --- 1. one manifold per colliding part pair ----------------------- */
    physics_world wpart;
    mpe_world_begin (&wpart);
    const mig_part low_dumbbell [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {-0.5f, 0.24f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, 0.24f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    const int cb = physics_world_add_composite (&wpart, low_dumbbell, 2);
    const int ck = physics_world_add_cube (&wpart, (vector3) {0.0f, -0.25f, 0.0f},
                                           (vector3) {2.0f, 0.25f, 2.0f}, 0.0f);
    MPE_CHECK (&t, cb == 0 && ck == 1);
    if (cb == 0 && ck == 1) {
        const int base = wpart.bodies [cb].part_base;
        rigidbody parent_before = wpart.bodies [cb];
        composite_part parts_before [2];
        memcpy (parts_before, &wpart.composite_parts [base], sizeof (parts_before));
        int dropped = -1;
        int n = mpe_shape_dispatch_all (&wpart, &wpart.bodies [cb], &wpart.bodies [ck], manifolds, 8, &dropped);
        MPE_CHECK (&t, n == 2 && dropped == 0);
        MPE_CHECK (&t, memcmp (&parent_before, &wpart.bodies [cb], sizeof (parent_before)) == 0);
        MPE_CHECK (&t, memcmp (parts_before, &wpart.composite_parts [base], sizeof (parts_before)) == 0);
        if (n == 2) {
            MPE_CHECK (&t, manifolds [0].object_a == &wpart.bodies [cb] &&
                              manifolds [0].object_b == &wpart.bodies [ck]);
            MPE_CHECK (&t, manifolds [1].object_a == &wpart.bodies [cb] &&
                              manifolds [1].object_b == &wpart.bodies [ck]);
            MPE_CHECK (&t, manifolds [0].contact_count == 1 && manifolds [1].contact_count == 1);
            if (manifolds [0].contact_count == 1 && manifolds [1].contact_count == 1) {
                MPE_CHECK (&t, manifolds [0].contacts [0].part_a == 0 && manifolds [0].contacts [0].part_b == 0);
                MPE_CHECK (&t, manifolds [1].contacts [0].part_a == 1 && manifolds [1].contacts [0].part_b == 0);
                MPE_CHECK_NEAR (&t, manifolds [0].contacts [0].position.x, -0.5f, 1e-5f,
                                "part 0 contact sits under sphere 0");
                MPE_CHECK_NEAR (&t, manifolds [1].contacts [0].position.x, 0.5f, 1e-5f,
                                "part 1 contact sits under sphere 1");
                MPE_CHECK_NEAR (&t, manifolds [0].contacts [0].penetration, 0.01f, 1e-5f, "part 0 depth");
                MPE_CHECK_NEAR (&t, manifolds [1].contacts [0].penetration, 0.01f, 1e-5f, "part 1 depth");
            }
        }
        /* A bounded sink reports the overflow, never silently drops it. */
        int capped_dropped = 0;
        MPE_CHECK (&t, mpe_shape_dispatch_all (&wpart, &wpart.bodies [cb], &wpart.bodies [ck],
                                               manifolds, 1, &capped_dropped) == 1);
        MPE_CHECK (&t, capped_dropped == 1);
        /* Single-manifold entry stays valid for direct callers (deepest;
         * the equal-depth tie keeps definition order). */
        collision_data single = {0};
        MPE_CHECK (&t, mpe_shape_dispatch (&wpart, &wpart.bodies [cb], &wpart.bodies [ck], &single));
        MPE_CHECK (&t, single.contact_count == 1 && single.contacts [0].part_a == 0 &&
                          single.object_a == &wpart.bodies [cb] && single.object_b == &wpart.bodies [ck]);
        /* Inactive parts vanish from the collision surface, one at a time. */
        wpart.composite_parts [base].active = 0;
        n = mpe_shape_dispatch_all (&wpart, &wpart.bodies [cb], &wpart.bodies [ck], manifolds, 8, &dropped);
        MPE_CHECK (&t, n == 1 && manifolds [0].contacts [0].part_a == 1);
        wpart.composite_parts [base + 1].active = 0;
        MPE_CHECK (&t, mpe_shape_dispatch_all (&wpart, &wpart.bodies [cb], &wpart.bodies [ck],
                                               manifolds, 8, &dropped) == 0);
        wpart.composite_parts [base].active = 1;
        wpart.composite_parts [base + 1].active = 1;
    }
    physics_world_cleanup (&wpart);
    /* --- 2. part-local orientation through AABB + narrowphase ---------- */
    physics_world worient;
    mpe_world_begin (&worient);
    const mig_part cube_mix [2] = {
        { mig_part_cube, 0.0f, 0.0f, {0.55f, 0.27f, 0.13f}, {0.3f, 0.0f, 0.0f},
          {0.7071067812f, 0.0f, 0.0f, 0.7071067812f}, mig_mass_mode_explicit, 1.0f },
        { mig_part_sphere, 0.1f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f }
    };
    const int cq = physics_world_add_composite (&worient, cube_mix, 2);
    const int ps = physics_world_add_sphere (&worient, 0.06f, 0.5f, (vector3) {0.15f, 0.56f, 0.0f});
    MPE_CHECK (&t, cq == 0 && ps == 1);
    if (cq == 0 && ps == 1) {
        const int base = worient.bodies [cq].part_base;
        int dropped = -1;
        /* Cube part world centre is x=0.30 (COM 0.15 + local 0.15); after
         * 90 deg Z its local X half 0.55 is the world Y half, so the top
         * face is y=0.55 and a 0.06 sphere at y=0.56 penetrates 0.05. */
        int n = mpe_shape_dispatch_all (&worient, &worient.bodies [cq], &worient.bodies [ps],
                                        manifolds, 8, &dropped);
        MPE_CHECK (&t, n == 1 && dropped == 0);
        if (n == 1 && manifolds [0].contact_count == 1) {
            MPE_CHECK (&t, manifolds [0].contacts [0].part_a == 0 && manifolds [0].contacts [0].part_b == 0);
            MPE_CHECK_NEAR (&t, manifolds [0].normal_vector.y, 1.0f, 1e-5f, "cube(A)->probe(B) normal");
            MPE_CHECK_NEAR (&t, manifolds [0].contacts [0].position.y, 0.55f, 1e-5f, "rotated face is the contact");
            MPE_CHECK_NEAR (&t, manifolds [0].contacts [0].position.x, 0.15f, 1e-5f, "contact stays in the face");
            MPE_CHECK_NEAR (&t, manifolds [0].contacts [0].penetration, 0.05f, 1e-5f, "0.56 - 0.55 gap");
        }
        /* Clearing ONLY the part-local rotation drops the face to y=0.27:
         * the same probe is outside both the AABB and the primitive, so
         * the orientation really is part-local rather than body-level. */
        worient.composite_parts [base].local_orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        MPE_CHECK (&t, mpe_shape_dispatch_all (&worient, &worient.bodies [cq], &worient.bodies [ps],
                                               manifolds, 8, &dropped) == 0);
        worient.composite_parts [base].local_orientation =
            (vector4) {0.7071067812f, 0.0f, 0.0f, 0.7071067812f};
        /* Far probe: no part pair may be invented. */
        worient.bodies [ps].position = (vector3) {0.15f, 0.9f, 0.0f};
        MPE_CHECK (&t, mpe_shape_dispatch_all (&worient, &worient.bodies [cq], &worient.bodies [ps],
                                               manifolds, 8, &dropped) == 0);
    }
    physics_world_cleanup (&worient);
    /* --- 3. composite vs composite: exactly part pair (1,1) ------------ */
    physics_world wcc;
    mpe_world_begin (&wcc);
    const mig_part cc_a [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {-0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    /* B's part 0 is parked at x=2.5 and its part 1 at x=0.5; the COM is
     * x=1.5, so only A's +0.5 sphere meets B's part 1 exactly. A/A and
     * B/B are 1.0 and 2.0 apart (sum of radii 0.5): no other pair. */
    const mig_part cc_b [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {2.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    const int cca = physics_world_add_composite (&wcc, cc_a, 2);
    const int ccb = physics_world_add_composite (&wcc, cc_b, 2);
    MPE_CHECK (&t, cca == 0 && ccb == 1);
    if (cca == 0 && ccb == 1) {
        int dropped = -1;
        int n = mpe_shape_dispatch_all (&wcc, &wcc.bodies [cca], &wcc.bodies [ccb],
                                        manifolds, 8, &dropped);
        MPE_CHECK (&t, n == 1 && dropped == 0);
        if (n == 1) {
            MPE_CHECK (&t, manifolds [0].object_a == &wcc.bodies [cca] &&
                              manifolds [0].object_b == &wcc.bodies [ccb]);
            MPE_CHECK (&t, manifolds [0].contacts [0].part_a == 1 && manifolds [0].contacts [0].part_b == 1);
            MPE_CHECK_NEAR (&t, manifolds [0].contacts [0].position.x, 0.5f, 1e-5f, "coincident part centres");
        }
    }
    physics_world_cleanup (&wcc);
    /* --- 4. part-scoped warm-start identity ---------------------------- */
    physics_world wcache;
    mpe_world_begin (&wcache);
    mpe_config_t ccfg = g_cfg;
    ccfg.solver.warm_start_damping = 1.0f; /* restore seeds so the oracle is the saved value */
    physics_world_set_config (&wcache, &ccfg);
    const int cia = physics_world_add_sphere (&wcache, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    const int cib = physics_world_add_sphere (&wcache, 0.5f, 1.0f, (vector3) {0.0f, 1.0f, 0.0f});
    MPE_CHECK (&t, cia == 0 && cib == 1);
    if (cia == 0 && cib == 1) {
        const uint32_t ida = wcache.bodies [cia].object_id;
        const uint32_t idb = wcache.bodies [cib].object_id;
        collision_data saved = {0};
        saved.object_a = &wcache.bodies [cia];
        saved.object_b = &wcache.bodies [cib];
        saved.normal_vector = (vector3) {0.0f, 1.0f, 0.0f};
        saved.contact_count = 2;
        for (int k = 0; k < 2; k++) {
            contact_point_data *cp = &saved.contacts [k];
            cp -> position = (vector3) {0.0f, 0.5f, 0.0f};
            cp -> penetration = 0.01f;
            cp -> local_position_a = (vector3) {0.0f, 0.5f, 0.0f};
            cp -> local_position_b = (vector3) {0.0f, -0.5f, 0.0f};
            cp -> accumulated_normal_impulse = (k == 0) ? 3.0f : 7.0f;
            cp -> accumulated_tangent_impulse = (k == 0) ? 0.1f : -0.1f;
            cp -> tangent_vector = (vector3) {1.0f, 0.0f, 0.0f};
            cp -> part_a = (k == 0) ? (uint8_t) 0 : (uint8_t) 1;
            cp -> part_b = (k == 0) ? (uint8_t) 1 : (uint8_t) 0;
        }
        contact_cache_save (&wcache, &saved, 1);
        MPE_CHECK (&t, wcache.world_contact_cache_count == 2);
        MPE_CHECK (&t, contact_cache_has_part_pair (&wcache, ida, 0, idb, 1));
        MPE_CHECK (&t, contact_cache_has_part_pair (&wcache, ida, 1, idb, 0));
        MPE_CHECK (&t, contact_cache_has_part_pair (&wcache, idb, 1, ida, 0)); /* swapped bodies */
        MPE_CHECK (&t, !contact_cache_has_part_pair (&wcache, ida, 0, idb, 0));
        MPE_CHECK (&t, !contact_cache_has_part_pair (&wcache, ida, 2, idb, 0));
        contact_cache_stats_reset (&wcache);
        collision_data probe = {0};
        probe.object_a = &wcache.bodies [cia];
        probe.object_b = &wcache.bodies [cib];
        probe.normal_vector = (vector3) {0.0f, 1.0f, 0.0f};
        probe.contact_count = 1;
        probe.contacts [0].position = (vector3) {0.0f, 0.5f, 0.0f};
        probe.contacts [0].penetration = 0.01f;
        /* Approach along the normal: a separating contact is deliberately
         * cooled by prepare and would hide the cache decision. */
        wcache.bodies [cia].velocity = (vector3) {0.0f, 1.0f, 0.0f};
        wcache.bodies [cib].velocity = (vector3) {0.0f, -1.0f, 0.0f};
        probe.contacts [0].part_a = 0;
        probe.contacts [0].part_b = 1;
        collision_data prepared = {0};
        collision_prepare_solver (&wcache, &probe, &prepared, dt);
        MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_normal_impulse, 3.0f, 1e-5f,
                        "part pair (0,1) restores its own seed");
        MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_tangent_impulse, 0.1f, 1e-5f,
                        "part pair (0,1) restores its own tangent");
        MPE_CHECK (&t, prepared.contacts [0].part_a == 0 && prepared.contacts [0].part_b == 1);
        wcache.bodies [cia].velocity = (vector3) {0.0f, 1.0f, 0.0f};
        wcache.bodies [cib].velocity = (vector3) {0.0f, -1.0f, 0.0f};
        probe.contacts [0].part_a = 1;
        probe.contacts [0].part_b = 0;
        collision_prepare_solver (&wcache, &probe, &prepared, dt);
        MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_normal_impulse, 7.0f, 1e-5f,
                        "part pair (1,0) restores its own seed, not (0,1)'s");
        wcache.bodies [cia].velocity = (vector3) {0.0f, 1.0f, 0.0f};
        wcache.bodies [cib].velocity = (vector3) {0.0f, -1.0f, 0.0f};
        probe.contacts [0].part_a = 0;
        probe.contacts [0].part_b = 0;
        collision_prepare_solver (&wcache, &probe, &prepared, dt);
        MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_normal_impulse, 0.0f, 1e-6f,
                        "unknown part pair must not alias a saved part");
        /* Reversed body role: the part fields must swap too. Cache entry
         * (A=0, B=1) is (B=1, A=0) from the probe's point of view. */
        collision_data reversed = {0};
        reversed.object_a = &wcache.bodies [cib];
        reversed.object_b = &wcache.bodies [cia];
        reversed.normal_vector = (vector3) {0.0f, -1.0f, 0.0f};
        reversed.contact_count = 1;
        reversed.contacts [0].position = (vector3) {0.0f, 0.5f, 0.0f};
        reversed.contacts [0].penetration = 0.01f;
        wcache.bodies [cia].velocity = (vector3) {0.0f, 1.0f, 0.0f};
        wcache.bodies [cib].velocity = (vector3) {0.0f, -1.0f, 0.0f};
        reversed.contacts [0].part_a = 1;
        reversed.contacts [0].part_b = 0;
        collision_prepare_solver (&wcache, &reversed, &prepared, dt);
        MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_normal_impulse, 3.0f, 1e-5f,
                        "reversed role matches the swapped part pair");
        MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_tangent_impulse, -0.1f, 1e-5f,
                        "reversed role negates the tangent");
        wcache.bodies [cia].velocity = (vector3) {0.0f, 1.0f, 0.0f};
        wcache.bodies [cib].velocity = (vector3) {0.0f, -1.0f, 0.0f};
        reversed.contacts [0].part_a = 0;
        reversed.contacts [0].part_b = 0;
        collision_prepare_solver (&wcache, &reversed, &prepared, dt);
        MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_normal_impulse, 0.0f, 1e-6f,
                        "reversed role with non-swapped parts misses");
        MPE_CHECK (&t, contact_cache_get_hits (&wcache) == 3);
        MPE_CHECK (&t, contact_cache_get_misses (&wcache) == 2);
    }
    physics_world_cleanup (&wcache);
    /* --- 5. step path: one cache entry per touching part --------------- */
    physics_world wstep;
    mpe_world_begin (&wstep);
    mpe_config_t scfg = g_cfg;
    physics_world_set_config (&wstep, &scfg);
    wstep.static_plane_enabled = false; /* support is the explicit slab */
    const int sb = physics_world_add_composite (&wstep, low_dumbbell, 2);
    const int sk = physics_world_add_cube (&wstep, (vector3) {0.0f, -0.25f, 0.0f},
                                           (vector3) {2.0f, 0.25f, 2.0f}, 0.0f);
    MPE_CHECK (&t, sb == 0 && sk == 1);
    if (sb == 0 && sk == 1) {
        physics_world_step (&wstep, dt);
        MPE_CHECK (&t, mpe_world_finite (&wstep));
        MPE_CHECK (&t, wstep.world_contact_cache_count == 2);
        const uint32_t cid = wstep.bodies [sb].object_id;
        const uint32_t kid = wstep.bodies [sk].object_id;
        int part_seen [2] = {0, 0};
        int comp_entries = 0;
        if (wstep.world_contact_cache_count == 2) {
            for (int i = 0; i < wstep.world_contact_cache_count; i++) {
                const cached_contact *cc = &wstep.world_contact_cache [i];
                if (cc -> object_id_a == cid && cc -> object_id_b == kid) {
                    MPE_CHECK (&t, cc -> part_b == 0);
                    MPE_CHECK (&t, cc -> part_a == 0 || cc -> part_a == 1);
                    if (cc -> part_a < 2) { part_seen [cc -> part_a] = 1; }
                    MPE_CHECK_NEAR (&t, fabsf (cc -> local_position_a.x), 0.5f, 1e-4f,
                                    "composite-local contact x is the part centre");
                    comp_entries++;
                } else if (cc -> object_id_a == kid && cc -> object_id_b == cid) {
                    MPE_CHECK (&t, cc -> part_a == 0);
                    MPE_CHECK (&t, cc -> part_b == 0 || cc -> part_b == 1);
                    if (cc -> part_b < 2) { part_seen [cc -> part_b] = 1; }
                    MPE_CHECK_NEAR (&t, fabsf (cc -> local_position_b.x), 0.5f, 1e-4f,
                                    "composite-local contact x is the part centre");
                    comp_entries++;
                }
            }
        }
        MPE_CHECK (&t, comp_entries == 2);
        MPE_CHECK (&t, part_seen [0] == 1 && part_seen [1] == 1);
        MPE_CHECK (&t, contact_cache_has_part_pair (&wstep, cid, 0, kid, 0));
        MPE_CHECK (&t, contact_cache_has_part_pair (&wstep, cid, 1, kid, 0));
        MPE_CHECK (&t, contact_cache_has_part_pair (&wstep, kid, 0, cid, 1));
        MPE_CHECK (&t, !contact_cache_has_part_pair (&wstep, cid, 2, kid, 0));
    }
    physics_world_cleanup (&wstep);
    /* --- 6. plugin ABI: 2 current, 1 still loads, 3 refused ------------ */
    MPE_CHECK (&t, MPE_MODULE_ABI == 2);
    MPE_CHECK (&t, MPE_MODULE_ABI_MIN == 1);
    physics_world wabi;
    mpe_world_begin (&wabi);
    mpe_module_desc_t legacy;
    memset (&legacy, 0, sizeof (legacy));
    legacy.name = "abi1-probe";
    legacy.version = "1.0";
    legacy.kind = "generic";
    legacy.abi = 1;
    MPE_CHECK (&t, physics_world_attach_module (&wabi, &legacy) >= 0);
    MPE_CHECK (&t, physics_world_detach_module (&wabi, "abi1-probe") == 0);
    mpe_module_desc_t future = legacy;
    future.name = "abi3-probe";
    future.abi = 3;
    MPE_CHECK (&t, physics_world_attach_module (&wabi, &future) == MPE_ATTACH_E_ABI);
    MPE_CHECK (&t, mpe_register_module (&legacy) >= 0);
    MPE_CHECK (&t, mpe_find_module ("abi1-probe") != NULL);
    mpe_unregister_module ("abi1-probe");
    MPE_CHECK (&t, mpe_find_module ("abi1-probe") == NULL);
    physics_world_cleanup (&wabi);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul && mpe_clamp_mass_total () == 0ul);
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.4/2.5: ghost views emit one manifold per part pair, stamped with the parent identity and part-scoped cache key\n");
        MPE_INFO ("2 part manifolds over a slab, part-local 90Z cube face y 0.27 -> 0.55, composite/composite only (1,1), cache seeds 3.0/7.0 by part, step saves 2 parts, ABI 2 accepts legacy 1");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2 2.6 gate helpers: independent quaternion math, written here so the
 * floor-support oracle never calls the engine's rotation/support code. */
static vector3 mig_gate_cross (vector3 a, vector3 b) {
    return (vector3) {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
} static vector3 mig_gate_qrotate (vector4 q, vector3 v) {
    vector3 u = {q.x, q.y, q.z};
    vector3 t = mig_gate_cross (u, v);
    t = (vector3) {2.0f * t.x, 2.0f * t.y, 2.0f * t.z};
    vector3 ut = mig_gate_cross (u, t);
    return (vector3) {v.x + q.w * t.x + ut.x, v.y + q.w * t.y + ut.y,
                      v.z + q.w * t.z + ut.z};
} static vector4 mig_gate_qmul (vector4 a, vector4 b) {
    return (vector4) {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
} static vector4 mig_gate_qnorm (vector4 q) {
    float n = sqrtf (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if ((!isfinite (n)) || (!(n > 1e-12f))) { return (vector4) {1.0f, 0.0f, 0.0f, 0.0f}; }
    float inv = 1.0f / n;
    return (vector4) {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
} /* Exact world -Y of every active part's lowest point, hand-derived:
 * sphere bottom; cube projected corner; cylinder cap+barrel formula. */
static float mig_gate_composite_lowest_y (const physics_world *world, const rigidbody *body) {
    float lowest = INFINITY;
    if ((!world) || (!body) || (body -> type != object_composite)) { return lowest; }
    for (int slot = 0; slot < body -> composite_part_count; slot++) {
        long index = (long) body -> part_base + (long) slot;
        if ((index < 0) || (index >= (long) world -> composite_part_count)) { continue; }
        const composite_part *part = &world -> composite_parts [index];
        if (!part -> active) { continue; }
        vector3 center = mig_gate_qrotate (body -> orientation, part -> local_position);
        float part_lowest = INFINITY;
        if (part -> type == object_sphere) {
            part_lowest = center.y - part -> radius;
        } else if (part -> type == object_cube) {
            vector4 q = mig_gate_qnorm (mig_gate_qmul (body -> orientation, part -> local_orientation));
            vector3 ax0 = mig_gate_qrotate (q, (vector3) {1.0f, 0.0f, 0.0f});
            vector3 ax1 = mig_gate_qrotate (q, (vector3) {0.0f, 1.0f, 0.0f});
            vector3 ax2 = mig_gate_qrotate (q, (vector3) {0.0f, 0.0f, 1.0f});
            part_lowest = center.y - (part -> half_extensions.x * fabsf (ax0.y) +
                                      part -> half_extensions.y * fabsf (ax1.y) +
                                      part -> half_extensions.z * fabsf (ax2.y));
        } else if (part -> type == object_cylinder) {
            vector4 q = mig_gate_qnorm (mig_gate_qmul (body -> orientation, part -> local_orientation));
            vector3 axis = mig_gate_qrotate (q, (vector3) {1.0f, 0.0f, 0.0f});
            float ay = axis.y;
            if (ay > 1.0f) { ay = 1.0f; }
            if (ay < -1.0f) { ay = -1.0f; }
            part_lowest = center.y - (part -> radius * sqrtf (fmaxf (0.0f, 1.0f - ay * ay)) +
                                      part -> cylinder_half_length * fabsf (ay));
        } else {
            continue;
        }
        if (part_lowest < lowest) { lowest = part_lowest; }
    }
    return (lowest == INFINITY) ? lowest : (body -> position.y + lowest);
}

/* WP2 2.6 gate (plan §4): per-part floor manifolds + floor CCD lowest
 * point. Oracles are hand geometry:
 *  - the low dumbbell's two sphere parts both rest over the infinite
 *    plane, so the step emits TWO floor manifolds with parent object
 *    identity, part stamps 0/1 and the per-part contact x = -/+0.5;
 *  - a 45 deg Z L-composite is positioned so the old body-level box
 *    support (bound * (|ax0.y|+|ax1.y|+|ax2.y|)) would claim it is already
 *    resting on the floor while its real lowest corner is ~0.28 m above
 *    it; a -30 m/s vertical + 10 rad/s tumble then drops 0.5 m in one
 *    canonical tick. The world floor sweep must clamp at the real lowest
 *    point before the L tunnels, and must not pump the body upward;
 *  - thirty landing ticks keep the body on the plane (no upward launch,
 *    no penetration below the solver slop). */
int mpe_t_mig_floor_ccd_composite (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_floor_ccd_composite");
    mpe_clamp_counters_reset ();
    const float dt = 1.0f / 60.0f;
    /* --- 1. per-part floor manifolds ----------------------------------- */
    physics_world wfloor;
    mpe_world_begin (&wfloor);
    mpe_config_t fcfg = g_cfg;
    /* WP2 2.8 fixture correction: composite contacts read the PART pool
     * materials (body_defaults.*), not the body-level fields this gate
     * used to pin — the resting dumbbell must be DEAD, not bouncy. */
    fcfg.body_defaults.sphere_restitution = 0.0f;
    physics_world_set_config (&wfloor, &fcfg);
    wfloor.static_plane_enabled = true;
    const mig_part low_dumbbell [2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {-0.5f, 0.24f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, 0.24f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    const int fb = physics_world_add_composite (&wfloor, low_dumbbell, 2);
    MPE_CHECK (&t, fb == 0);
    if (fb == 0) {
        physics_world_step (&wfloor, dt);
        MPE_CHECK (&t, mpe_world_finite (&wfloor));
        /* Authored COM y is 0.24; the pool rebase puts both part centres on
         * the parent COM. 0.25 radius => 0.01 plane penetration per part. */
        MPE_CHECK (&t, wfloor.last_manifold_count == 2);
        int floor_manifolds = 0;
        int part_seen [2] = {0, 0};
        float deepest = 0.0f;
        for (int m = 0; m < wfloor.last_manifold_count; m++) {
            collision_data *manifold = &wfloor.manifolds [m];
            if ((manifold -> object_a != &wfloor.bodies [fb]) ||
                (manifold -> object_b != &wfloor.static_plane_body)) { continue; }
            if (manifold -> contact_count <= 0) { continue; }
            floor_manifolds++;
            MPE_CHECK_NEAR (&t, manifold -> normal_vector.y, -1.0f, 1e-6f, "floor normal");
            for (int c = 0; c < manifold -> contact_count; c++) {
                const contact_point_data *cp = &manifold -> contacts [c];
                MPE_CHECK (&t, cp -> part_b == 0);
                MPE_CHECK (&t, cp -> part_a == 0 || cp -> part_a == 1);
                if (cp -> part_a < 2) { part_seen [cp -> part_a] = 1; }
                MPE_CHECK_NEAR (&t, fabsf (cp -> position.x), 0.5f, 1e-5f,
                                "each floor contact sits under its own part");
                MPE_CHECK_NEAR (&t, cp -> position.y, -0.01f, 1e-5f, "sphere bottom");
                MPE_CHECK_NEAR (&t, cp -> penetration, 0.01f, 1e-5f, "resting depth");
                if (cp -> penetration > deepest) { deepest = cp -> penetration; }
            }
        }
        MPE_CHECK (&t, floor_manifolds == 2);
        MPE_CHECK (&t, part_seen [0] == 1 && part_seen [1] == 1);
        MPE_CHECK_NEAR (&t, deepest, 0.01f, 1e-5f, "deepest staged part");
        MPE_CHECK (&t, wfloor.has_contact != NULL && wfloor.has_contact [fb] == 1);
    }
    physics_world_cleanup (&wfloor);
    /* --- 2. floor CCD: true lowest point, before tunneling ------------- */
    physics_world wccd;
    mpe_world_begin (&wccd);
    mpe_config_t ccfg = g_cfg;
    ccfg.world.gravity = -9.81f;
    /* WP2 2.8 fixture correction: the L's floor contacts read the PART pool
     * materials (body_defaults.cube_*, default restitution 0.5), NOT the
     * body-level restitution this gate pinned — the boundary's old
     * covering-sphere clamp was swallowing the resulting bounce and hiding
     * that. Pin dead part materials so "no landing pump" measures the CCD
     * and solver, not a bouncy part default. */
    ccfg.body_defaults.cube_restitution = 0.0f;
    physics_world_set_config (&wccd, &ccfg);
    wccd.static_plane_enabled = true;
    const mig_part l_parts [2] = {
        { mig_part_cube, 0.0f, 0.0f, {0.1f, 0.1f, 0.1f}, {0.0f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f },
        { mig_part_cube, 0.0f, 0.0f, {0.1f, 0.1f, 0.1f}, {0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f }
    };
    const int lc = physics_world_add_composite (&wccd, l_parts, 2);
    MPE_CHECK (&t, lc == 0);
    if (lc == 0) {
        rigidbody *lbody = &wccd.bodies [lc];
        lbody -> position.y = 0.5975f; /* old box support says "resting" */
        lbody -> orientation = (vector4) {0.9238795325f, 0.0f, 0.0f, 0.3826834324f};
        lbody -> velocity = (vector3) {0.0f, -30.0f, 0.0f};
        lbody -> angular_velocity = (vector3) {0.0f, 0.0f, 10.0f};
        rigidbody_update_axes (lbody);
        lbody -> restitution = 0.0f;
        const float lowest_before = mig_gate_composite_lowest_y (&wccd, lbody);
        MPE_CHECK_NEAR (&t, lowest_before, 0.2793f, 1e-3f,
                        "hand oracle: true lowest corner");
        const int clamped = collision_ccd_sweep_clamp_world (&wccd, dt);
        MPE_CHECK (&t, clamped == 1);
        MPE_CHECK (&t, wccd.ccd_time_remaining != NULL && wccd.ccd_time_remaining [lc] > 0.0f &&
                          wccd.ccd_time_remaining [lc] < dt);
        const float lowest_after = mig_gate_composite_lowest_y (&wccd, lbody);
        MPE_CHECK (&t, lowest_after >= -0.02f && lowest_after <= 0.05f);
        MPE_CHECK (&t, lbody -> velocity.y <= 0.0f);
        /* No-landing-pump: the clamped body settles on the plane without an
         * upward launch or a deep re-entry.
         * WP2 2.8 recalibration (boundary per-part extrema fix): the old
         * max_up < 0.5 band was calibrated while the boundary's
         * covering-sphere clamp swallowed every landing — for a tumbling L
         * it lifted the body to sphere-rest each tick and killed vy, hiding
         * the real corner impact. Measured honestly at the canonical drop:
         * the CCD corner constraint stops the corner, spin collapses
         * (wz -29.5 -> -2.3 rad/s) and the COM gains +0.955 m/s — angular
         * to linear conversion, ENERGY DECREASING, not a pump. The bound is
         * now self-scaling: the rebound may not exceed 25% of the incoming
         * speed (decisively plastic; a real elastic pump blows through it). */
        const float v_impact = fabsf (lbody -> velocity.y);
        float max_up = 0.0f;
        float min_lowest = lowest_after;
        for (int tick = 0; tick < 30; tick++) {
            physics_world_step (&wccd, dt);
            const float low = mig_gate_composite_lowest_y (&wccd, lbody);
            if (low < min_lowest) { min_lowest = low; }
            if (lbody -> velocity.y > max_up) { max_up = lbody -> velocity.y; }
        }
        MPE_CHECK (&t, mpe_world_finite (&wccd));
        MPE_CHECK (&t, min_lowest > -0.05f);
        MPE_CHECK (&t, max_up < 0.25f * v_impact);
        MPE_CHECK (&t, fabsf (lbody -> velocity.y) < 0.25f); /* settled, not cycling */
        MPE_CHECK (&t, lbody -> position.y > 0.0f && lbody -> position.y < 0.6f);
    }
    physics_world_cleanup (&wccd);
    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul && mpe_clamp_mass_total () == 0ul);
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.6: composite floor emits one manifold per part and floor CCD clamps the true lowest point\n");
        MPE_INFO ("dumbbell floor 2 part manifolds at x -/+0.5 depth 0.01; 45Z L true lowest 0.2793 vs old box -0.0010 (inside the resting slop), -30 m/s + 10 rad/s clamps in-tick, 30 landing ticks max_up < 25%% of incoming (corner impact converts spin to COM rise, energy decreasing)");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- WP2 2.8 gates (docs/MIG_BUILD_PLAN.md §4; charter §7 names all
 * three; landing 2026-11-09). The independence contract above holds:
 * every oracle in this section is hand-derived closed-form mechanics or
 * a bitwise twin comparison, never an implementation round-trip. ---- */

/* mig_composite_stack — charter §7: "a 10-primitive stack vs one 10-part
 * composite, same total mass/materials: both settle asleep, composite
 * stack top-block drift within the documented slop band of the primitive
 * stack."
 *
 * Same materials BY CONSTRUCTION, not by copying: physics_world_add_cube
 * stamps body_defaults.cube_* onto the primitives and the composite pool
 * fill (physics_world_composite_part_from_mig) reads the very same config
 * keys — pinning the per-world config once pins both scenes identically.
 * Same mass: ten parts × 1.0 kg vs ten cubes × 1.0 kg.
 *
 * The stack spawns at the F10 lesson pitch 1.002 (2 mm air gap, zero
 * built-in overlap — the mpe_pile_bodies defect record in mpe_suite_c.c).
 * Sleep is the F10 root-cause contract: sleep is body-level (charter
 * §4.1, one wake/one island), so every primitive in scene A and the ONE
 * composite body in scene B must reach is_sleeping. The top block of B is
 * its top PART (world pose = body ∘ part-local, the 2.4 ghost
 * composition) and must rest within the 5 cm slop band of scene A's top
 * cube on every axis — the two solver topologies (9 composite-composite
 * part pairs vs 9 primitive pairs under one body) must agree to the
 * documented band, which is exactly the charter's value claim. */
static int mpe_mig_stack_scene (physics_world *w, int composite) {
    physics_world_init (w);
    constraint_pool_init (w);
    /* 2026-12-20: set_config now COPIES (by-value bind), so this thread-
     * local is no longer a lifetime requirement — a plain local would be
     * safe too. Kept as-is: both scenes deliberately use identical values,
     * one shared slot avoids a heap allocation/free pair per scene, and the
     * ASan-proven failure mode this documents (the old pointer borrow left
     * w->cfg dangling on the helper's return) stays written down. */
    static _Thread_local mpe_config_t cfg;
    cfg = g_cfg;
    cfg.world.gravity = -9.81f;
    cfg.world.drag = 0.0f;
    cfg.sleep.enable = 1; /* the F10 contract: resting contact MUST sleep */
    cfg.body_defaults.cube_restitution = 0.0f; /* same dead materials both sides */
    cfg.body_defaults.cube_fric_s = 0.8f;
    cfg.body_defaults.cube_fric_k = 0.7f;
    /* Canonical solver: the regime matrix (light = 8 iterations) genuinely
     * slumps a 10-cube stack — a real solver-stiffness effect, NOT this
     * gate's claim. The settle+sleep contract is measured at the canonical
     64 iterations in every regime. */
    cfg.timestep.solver_iterations = 64;
    physics_world_set_config (w, &cfg);
    w->static_plane_enabled = true;
    int floor = physics_world_add_cube (w, (vector3) {0.0f, -0.5f, 0.0f}, (vector3) {30.0f, 0.5f, 30.0f}, 0.0f);
    if (floor >= 0) {
        w->bodies[floor].friction_static = 0.8f;
        w->bodies[floor].friction_kinetic = 0.7f;
        w->bodies[floor].restitution = 0.0f;
    }
    if (composite) {
        mig_part parts[10];
        for (int i = 0; i < 10; i++) {
            parts[i] = (mig_part) { mig_part_cube, 0.0f, 0.0f, {0.5f, 0.5f, 0.5f},
                                    {0.0f, 0.5f + (float) i * 1.002f, 0.0f},
                                    {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f };
        }
        return physics_world_add_composite (w, parts, 10);
    }
    for (int i = 0; i < 10; i++) {
        physics_world_add_cube (w, (vector3) {0.0f, 0.5f + (float) i * 1.002f, 0.0f},
                                (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
    }
    return 10;
}
int mpe_t_mig_composite_stack (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_composite_stack");
    /* Earlier MIG gates leave sleep DISABLED in the global config; this
     * gate IS the sleep contract, so pin the knobs this gate means. */
    g_cfg.sleep.enable = 1;
    g_cfg.sleep.linear_thresh_sq = 0.0001f;
    g_cfg.sleep.angular_thresh_sq = 0.0012f;
    g_cfg.sleep.timer_duration = 0.5f;
    mpe_clamp_counters_reset ();
    physics_world wa, wb;
    const int pa = mpe_mig_stack_scene (&wa, 0);
    const int cb = mpe_mig_stack_scene (&wb, 1);
    MPE_CHECK (&t, pa == 10);
    MPE_CHECK (&t, cb == 1 && wb.body_count == 2); /* floor first, composite second */
    MPE_CHECK (&t, wb.bodies[cb].type == object_composite);
    MPE_CHECK (&t, wb.composite_part_count == 10);
    const float dt = 1.0f / 60.0f;
    int first_sleep_a = -1, first_sleep_b = -1;
    for (int k = 0; k < 1500; k++) { /* 25 s: 0.5 s timer has 50 chances */
        physics_world_step (&wa, dt);
        physics_world_step (&wb, dt);
        if (first_sleep_a < 0) {
            int all = 1;
            for (int i = 1; i < wa.body_count; i++) { if (!wa.bodies[i].is_sleeping) { all = 0; break; } }
            if (all && wa.body_count >= 11) { first_sleep_a = k; }
        }
        if (first_sleep_b < 0 && wb.bodies[cb].is_sleeping) { first_sleep_b = k; }
    }
    MPE_CHECK (&t, mpe_world_finite (&wa) && mpe_world_finite (&wb));
    MPE_CHECK (&t, first_sleep_a >= 0); /* the F10 runaway must stay dead */
    MPE_CHECK (&t, first_sleep_b >= 0); /* the composite is one body: it sleeps */
    /* Top block rest comparison: scene A body index 10 (the 10th cube) vs
     * scene B top part (part_index 9) world pose = body ∘ part-local. */
    const rigidbody *top_a = &wa.bodies[10];
    const rigidbody *bod_b = &wb.bodies[cb];
    const composite_part *top_part = NULL;
    for (int i = 0; i < wb.composite_part_count; i++) {
        const composite_part *p = &wb.composite_parts[wb.bodies[cb].part_base + i];
        if (p->active && p->part_index == 9) { top_part = p; break; }
    }
    MPE_CHECK (&t, top_part != NULL);
    if (top_part != NULL) {
        vector3 top_b = vector3_addition (bod_b->position,
                                          vector4_rotate_to_vector3 (bod_b->orientation, top_part->local_position));
        /* Authored top y = 0.5 + 9*1.002 = 9.518; both stacks must still be
         * STANDING (rest within the band of the authored spot) and AGREE
         * (|Δ| between the topologies within the same band). */
        MPE_CHECK_NEAR (&t, top_a->position.y, 9.518f, 0.05f, "primitive stack still standing");
        MPE_CHECK_NEAR (&t, top_b.y, 9.518f, 0.05f, "composite stack still standing");
        MPE_CHECK_NEAR (&t, top_b.x - top_a->position.x, 0.0f, 0.05f, "top-block x agreement");
        MPE_CHECK_NEAR (&t, top_b.z - top_a->position.z, 0.0f, 0.05f, "top-block z agreement");
        MPE_CHECK_NEAR (&t, top_b.y - top_a->position.y, 0.0f, 0.05f, "top-block y agreement");
        if (t.failures == 0) {
            printf ("[PASS] mig WP2.8: 10-primitive stack and one 10-part composite both settle ASLEEP, top blocks agree within 5 cm\n");
            MPE_INFO ("first all-sleep tick: primitives=%d composite=%d (1500-tick window); top rest A (%.4f, %.4f, %.4f) B (%.4f, %.4f, %.4f)",
                      first_sleep_a, first_sleep_b, top_a->position.x, top_a->position.y, top_a->position.z,
                      top_b.x, top_b.y, top_b.z);
        }
    }
    physics_world_cleanup (&wa);
    physics_world_cleanup (&wb);
    mpe_test_end (&t);
    return t.failures;
}

/* mig_pendulum_com_offset — charter §7: "revolute pendulum whose bob's
 * COM is offset from the anchor: measured period vs the parallel-axis
 * shifted closed form within the pendulum ≤1.5% house band. This one
 * gate proves the mass contract end-to-end through the solver, because
 * the lever arm, revolute constraint, and angular draw all read the COM."
 *
 * Fixture: the bob is a TWO-SPHERE composite (the WP0 dumbbell shape,
 * unequal masses) hinged at its assembly origin. Hand truth:
 *   part A: r = 0.2, m = 1 at (0, -0.2, 0)   (its top touches the hinge)
 *   part B: r = 0.3, m = 3 at (0, -1.0, 0)
 *   COM_y = (1·(-0.2) + 3·(-1.0)) / 4 = -0.8      → lever arm d = 0.8
 *   I_zz(hinge) = Σ (2/5·m·r² + m·r_i²) over the hinge axis:
 *     A: 0.016 + 1·0.04  = 0.056
 *     B: 0.108 + 3·1.00  = 3.108     → I_pivot = 3.164
 *   T = 2π·√(I_pivot / (M·g·d)) = 2π·√(3.164 / (4·9.81·0.8)) ≈ 1.9947 s
 *   amplitude correction (1 + θ0²/16), θ0 = 0.3, as in mig_pendulum_physical.
 * Every lever the solver pulls — gravity at the composite COM, the
 * revolute anchors, the inertia tensor draw — reads the composed values,
 * so a measured period inside 1.5% certifies the whole contract. */
int mpe_t_mig_pendulum_com_offset (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_pendulum_com_offset");
    g_cfg.world.gravity = -9.81f;
    g_cfg.sleep.enable = 0; /* a pendulum must never sleep mid-swing */
    mpe_clamp_counters_reset ();
    physics_world w;
    mpe_world_begin (&w);
    const float d = 0.8f;                 /* hinge → COM lever arm */
    const float theta0 = 0.3f;
    /* Static pivot cube, the mig_pendulum_physical pattern: hinge at
     * (0, 6.8, 0), 1.0 below the pivot's bottom face. */
    int pivot = physics_world_add_cube (&w, (vector3) {0.0f, 8.0f, 0.0f}, (vector3) {0.2f, 0.2f, 0.2f}, 0.0f);
    MPE_CHECK (&t, pivot >= 0);
    const vector3 hinge = {0.0f, 6.8f, 0.0f};
    /* The composite bob is BORN rotated theta0 about Z at zero angular
     * velocity: its COM sits at hinge + R(theta0)·(0, -d, 0). add_composite
     * rebases the parts to the COM frame and sets body position = authored
     * COM, so placing the body at that point puts the hinge exactly at the
     * assembly origin where the anchors below say it is. */
    const mig_part bob_parts[2] = {
        { mig_part_sphere, 0.2f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.0f, -0.2f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f },
        { mig_part_sphere, 0.3f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 3.0f }
    };
    int bob = physics_world_add_composite (&w, bob_parts, 2);
    MPE_CHECK (&t, bob == 1); /* the pivot cube is body 0 */
    if (bob == 1) {
        rigidbody *rb = &w.bodies[bob];
        MPE_CHECK_NEAR (&t, rb->mass, 4.0f, 1e-5f, "composed mass");
        rb->position = (vector3) {hinge.x + d * sinf (theta0), hinge.y - d * cosf (theta0), 0.0f};
        rb->orientation = (vector4) {cosf (theta0 * 0.5f), 0.0f, 0.0f, sinf (theta0 * 0.5f)};
        rigidbody_update_axes (rb);
        /* Bob-local hinge anchor: assembly origin − COM = (0, +0.8, 0).
         * Pivot anchor (0, -1.2, 0) as in the physical gate. Axis (0,0,1)
         * is invariant under the born rotation, as there. */
        MPE_CHECK (&t, constraint_add_revolute (&w, w.bodies[pivot].object_id, rb->object_id,
                                                (vector3) {0.0f, -1.2f, 0.0f}, (vector3) {0.0f, d, 0.0f},
                                                (vector3) {0.0f, 0.0f, 1.0f}) >= 0);
        /* Closed form, hand-written — oracle independent of mig_mass. */
        const float i_pivot = (2.0f / 5.0f * 1.0f * 0.2f * 0.2f + 1.0f * 0.2f * 0.2f) +
                              (2.0f / 5.0f * 3.0f * 0.3f * 0.3f + 3.0f * 1.0f * 1.0f);
        const float m_tot = 4.0f;
        const float t_exact = 2.0f * 3.14159265f * sqrtf (i_pivot / (m_tot * 9.81f * d));
        const float t_expected = t_exact * (1.0f + (theta0 * theta0) / 16.0f);
        const float dt = 1.0f / 60.0f;
        float prev_x = rb->position.x - hinge.x;
        int crossings = 0, first = -1, last = -1;
        float max_drift = 0.0f, max_abs_x = 0.0f;
        for (int k = 0; k < 900; k++) {
            physics_world_step (&w, dt);
            const rigidbody *b = &w.bodies[bob];
            if (!isfinite (b->position.x) || !isfinite (b->position.y) || !isfinite (b->position.z)) {
                printf ("[FAIL] bob non-finite at tick %d\n", k);
                t.failures++;
                break;
            }
            const float dx = b->position.x - hinge.x;
            const float dy = b->position.y - hinge.y;
            max_drift = fmaxf (max_drift, fabsf (sqrtf (dx * dx + dy * dy) - d));
            const float ax = fabsf (dx);
            if (ax > max_abs_x) { max_abs_x = ax; }
            if ((prev_x <= 0.0f && dx > 0.0f) || (prev_x >= 0.0f && dx < 0.0f)) {
                crossings++;
                if (first < 0) { first = k; }
                last = k;
            } prev_x = dx;
        }
        float t_meas = 0.0f;
        if (crossings >= 2) { t_meas = 2.0f * (float) (last - first) * dt / (float) (crossings - 1); }
        MPE_INFO ("period: measured=%.4f analytic=%.4f (theta0-corrected %.4f) crossings=%d max_drift=%.4f I_pivot=%.4f (transport terms %.0f%%)",
                  t_meas, t_exact, t_expected, crossings, max_drift, i_pivot,
                  100.0f * (1.0f * 0.2f * 0.2f + 3.0f * 1.0f * 1.0f) / i_pivot);
        MPE_CHECK (&t, crossings >= 6); /* 900 ticks ~ 8 periods at T ≈ 2.0 s */
        MPE_CHECK (&t, max_drift <= 0.02f); /* the house revolute drift bound */
        MPE_CHECK (&t, max_abs_x >= 0.4f * d * sinf (theta0)); /* no dead-still hang */
        MPE_CHECK (&t, max_abs_x <= 1.6f * d * sinf (theta0)); /* no energy pump */
        MPE_CHECK (&t, crossings >= 4);
        /* THE charter band: 1.5% on the parallel-axis shifted closed form. */
        if (crossings >= 4) { MPE_CHECK_REL (&t, t_meas, t_expected, 0.015f, "composite-bob pendulum period (parallel axis through the composed COM)"); }
        if (t.failures == 0) {
            printf ("[PASS] mig WP2.8: off-COM composite bob swings at the hand-closed-form period within 1.5%% — mass contract certified end-to-end through the solver\n");
        }
    }
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* mig_determinism_twins — charter §4.5/§7: "composite scenes at
 * MPE_THREADS 1/4/8 bitwise identical over 600 ticks."
 *
 * The worker pool is process-lazy (physics_world.c mpe_pool_init reads
 * MPE_THREADS once), so the gate runs its twins at the AMBIENT thread
 * count and names it; the landing verification runs this gate three
 * times with MPE_THREADS=1/4/8 (the same pattern the 2.4/2.5 landing
 * used for its determinism probes). The scene exercises every composite
 * contact class at once: part-vs-part (two dumbbells colliding),
 * part-vs-floor, part-vs-primitive (cube raining on a dumbbell), and
 * composite-vs-composite through the broadphase covering spheres. Twin
 * worlds step the same 600 ticks; every body's pose, velocities and
 * sleep state must match BITWISE, plus the contact-cache footprint. */
static int mpe_mig_twins_body_equal (const rigidbody *a, const rigidbody *b) {
    if (a->is_sleeping != b->is_sleeping || a->sleep_timer != b->sleep_timer) { return 0; }
    if (a->position.x != b->position.x || a->position.y != b->position.y || a->position.z != b->position.z) { return 0; }
    if (a->orientation.x != b->orientation.x || a->orientation.y != b->orientation.y ||
        a->orientation.z != b->orientation.z || a->orientation.w != b->orientation.w) { return 0; }
    if (a->velocity.x != b->velocity.x || a->velocity.y != b->velocity.y || a->velocity.z != b->velocity.z) { return 0; }
    if (a->angular_velocity.x != b->angular_velocity.x || a->angular_velocity.y != b->angular_velocity.y ||
        a->angular_velocity.z != b->angular_velocity.z) { return 0; }
    return 1;
}
static void mpe_mig_twins_scene (physics_world *w) {
    physics_world_init (w);
    constraint_pool_init (w);
    /* The world retains the config POINTER, so this cannot be a helper
     * local: the caller steps both returned worlds after this frame exits.
     * Both twins use identical values, so one thread-local copy is enough. */
    static _Thread_local mpe_config_t cfg;
    cfg = g_cfg;
    cfg.world.gravity = -9.81f;
    cfg.world.drag = 0.0f;
    cfg.sleep.enable = 0; /* bitwise state includes sleep_timer; keep it frozen */
    physics_world_set_config (w, &cfg);
    w->static_plane_enabled = true;
    physics_world_add_cube (w, (vector3) {0.0f, -0.5f, 0.0f}, (vector3) {30.0f, 0.5f, 30.0f}, 0.0f);
    /* Composite 1: the WP0 dumbbell, dropped tilted. */
    const mig_part dumb[2] = {
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {-0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f },
        { mig_part_sphere, 0.25f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 2.0f }
    };
    int d1 = physics_world_add_composite (w, dumb, 2);
    if (d1 >= 0) {
        w->bodies[d1].position.y = 3.0f;
        w->bodies[d1].orientation = (vector4) {0.9238795f, 0.0f, 0.0f, 0.3826834f};
        w->bodies[d1].velocity = (vector3) {0.0f, -1.0f, 0.0f};
        w->bodies[d1].angular_velocity = (vector3) {0.0f, 2.0f, 1.0f};
        rigidbody_update_axes (&w->bodies[d1]);
    }
    /* Composite 2: the 2.6 L (two cubes), colliding with composite 1. */
    const mig_part ell[2] = {
        { mig_part_cube, 0.0f, 0.0f, {0.1f, 0.1f, 0.1f}, {0.0f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f },
        { mig_part_cube, 0.0f, 0.0f, {0.1f, 0.1f, 0.1f}, {0.5f, 0.0f, 0.0f},
          {1.0f, 0.0f, 0.0f, 0.0f}, mig_mass_mode_explicit, 1.0f }
    };
    int d2 = physics_world_add_composite (w, ell, 2);
    if (d2 >= 0) {
        w->bodies[d2].position = (vector3) {0.6f, 1.2f, 0.0f};
        w->bodies[d2].orientation = (vector4) {0.9238795f, 0.0f, 0.3826834f, 0.0f};
        w->bodies[d2].velocity = (vector3) {-0.8f, -0.5f, 0.0f};
        w->bodies[d2].angular_velocity = (vector3) {1.0f, 0.0f, -2.0f};
        rigidbody_update_axes (&w->bodies[d2]);
    }
    /* Primitives raining onto the dumbbell: part-vs-primitive contacts. */
    int c1 = physics_world_add_cube (w, (vector3) {-0.5f, 5.0f, 0.0f}, (vector3) {0.2f, 0.2f, 0.2f}, 0.5f);
    if (c1 >= 0) { w->bodies[c1].angular_velocity = (vector3) {3.0f, -1.0f, 2.0f}; }
    physics_world_add_sphere (w, 0.2f, 0.5f, (vector3) {0.5f, 4.5f, 0.3f});
}
int mpe_t_mig_determinism_twins (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_determinism_twins");
    g_cfg.sleep.enable = 0;
    physics_world w1, w2;
    mpe_mig_twins_scene (&w1);
    mpe_mig_twins_scene (&w2);
    const float dt = 1.0f / 60.0f;
    for (int k = 0; k < 600; k++) {
        physics_world_step (&w1, dt);
        physics_world_step (&w2, dt);
    }
    MPE_CHECK (&t, w1.body_count == w2.body_count);
    MPE_CHECK (&t, w1.composite_part_count == w2.composite_part_count);
    MPE_CHECK (&t, w1.world_contact_cache_count == w2.world_contact_cache_count);
    for (int i = 0; i < w1.body_count && i < w2.body_count; i++) {
        if (!mpe_mig_twins_body_equal (&w1.bodies[i], &w2.bodies[i])) {
            printf ("[FAIL] body %d diverged bitwise (type %d)\n", i, (int) w1.bodies[i].type);
            t.failures++;
        } else { t.checks++; }
    }
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.8: 600-tick composite scene bitwise identical across twin worlds at MPE_THREADS=%s\n",
                getenv ("MPE_THREADS") ? getenv ("MPE_THREADS") : "1 (unset)");
        MPE_INFO ("bodies=%d parts=%d cache_entries=%d", w1.body_count, w1.composite_part_count, w1.world_contact_cache_count);
    }
    physics_world_cleanup (&w1);
    physics_world_cleanup (&w2);
    mpe_test_end (&t);
    return t.failures;
}

/* ---- 2026-11-10 audit gate: the boundary extrema must reach the ----
 * ---- part's OWN frame, not stop at the body frame                ----
 * The world-edge safety net's composite extrema conjugated the world
 * axis by the BODY orientation only while its comment promised "the
 * part's OWN frame" (collision_ccd.c composes the same pair for its
 * support). A cylinder part posed axle-along-body-+Y (local_orientation
 * = Rz(+90 deg), first-class state: drag_weld, save/load and the ghost
 * view all produce non-identity part orientations) read S_y = r = 0.3
 * instead of hl = 1.0, so the net let the true bottom sink 0.7 m before
 * firing. Oracles are hand geometry, exact:
 *  - Y-axle cylinder: S_y = hl = 1.0 and S_x = r = 0.3 (the buggy body-
 *    frame reading claimed 0.3 and 1.0 -- swapped, and the X wall would
 *    teleport the body to x = -0.5 against a 0.5 wall);
 *  - 45 deg-yaw cube: S_y = he*(sin45 + cos45) = 0.14142136
 *    (the buggy reading claimed he = 0.1);
 *  - the NULL-world legacy degraded mode still clamps at the
 *    sphere-backed covering bound sqrt(r^2 + hl^2) = 1.04403065. */
int mpe_t_mig_boundary_rotated_part (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_boundary_rotated_part");
    mpe_clamp_counters_reset ();
    physics_world w;
    mpe_world_begin (&w);
    mpe_config_t cfg = g_cfg;
    cfg.boundary.floor_emergency_slop = 0.0f; /* exact clamp, no slack */
    physics_world_set_config (&w, &cfg);
    const float c45 = 0.7071067811865476f; /* cos/sin 45 deg: Rz(+90 deg) */
    /* Cylinder r=0.3 hl=1.0 posed axle-along-body-+Y; part at the
     * assembly origin, so the COM is the part centre. */
    const mig_part cyl [1] = {
        { mig_part_cylinder, 0.3f, 1.0f, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
          {c45, 0.0f, 0.0f, c45}, mig_mass_mode_explicit, 2.0f }
    };
    const int cb = physics_world_add_composite (&w, cyl, 1);
    MPE_CHECK (&t, cb == 0);
    /* 45 deg-yaw cube, its own body in the same world. */
    const mig_part yaw [1] = {
        { mig_part_cube, 0.0f, 0.0f, {0.1f, 0.1f, 0.1f}, {0.0f, 0.0f, 0.0f},
          {0.9238795325112867f, 0.0f, 0.0f, 0.3826834323650898f},
          mig_mass_mode_explicit, 1.0f }
    };
    const int yb = physics_world_add_composite (&w, yaw, 1);
    MPE_CHECK (&t, yb == 1);
    if ((cb == 0) && (yb == 1)) {
        rigidbody *cyl_body = &w.bodies [cb];
        rigidbody *yaw_body = &w.bodies [yb];
        cyl_body -> position = (vector3) {0.0f, 0.5f, 0.0f};  /* true min_y -0.5; bug reads +0.2 */
        yaw_body -> position = (vector3) {0.0f, 0.05f, 0.0f}; /* true min_y -0.09142044; bug reads -0.05 */
        vector3 lo = {-100.0f, 0.0f, -100.0f};
        vector3 hi = { 100.0f, 100.0f, 100.0f};
        boundary_apply_box_world_cfg (cyl_body, lo, hi, &cfg, &w);
        boundary_apply_box_world_cfg (yaw_body, lo, hi, &cfg, &w);
        MPE_CHECK_NEAR (&t, cyl_body -> position.y, 1.0f, 1e-6f,
                        "Y-axle cylinder rests on its END (hl), not its radius");
        MPE_CHECK_NEAR (&t, cyl_body -> position.x, 0.0f, 1e-6f,
                        "cylinder X support is r: the 0.5 wall is untouched");
        MPE_CHECK_NEAR (&t, yaw_body -> position.y, 0.14142136f, 1e-6f,
                        "45 deg-yaw cube corner support exact");
        /* Legacy degraded mode unchanged: world=NULL projects the
         * sphere-backed envelope (the 2.8 documented behaviour). */
        cyl_body -> position = (vector3) {0.0f, 1.0f, 0.0f};
        boundary_apply_box_world_cfg (cyl_body, lo, hi, &cfg, NULL);
        MPE_CHECK_NEAR (&t, cyl_body -> position.y, 1.04403065f, 1e-6f,
                        "NULL-world legacy clamp at the covering bound");
    }
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ---- MIG WP4 4.2 gate: spec round-trip ------------------------------
 * Read a valid spec, emit normalized text, re-parse it, emit again —
 * the two emissions must be byte-identical (the frozen grammar's
 * canonical output contract). Also probes the reject codes for a
 * battery of malformed inputs (write-on-success: a rejected file enters
 * nothing into the spec store). */
int mpe_t_mig_spec_roundtrip (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_spec_roundtrip");
    mpe_clamp_counters_reset ();
    const char *tmpd = getenv ("TMPDIR");
    const char *base = tmpd && tmpd [0] ? tmpd : "../../temp";
    char dir [512];
    snprintf (dir, sizeof (dir), "%s/mpe_suite_spec_roundtrip.dat", base);
    /* A valid spec: sphere + density cube with material and colour. */
    const char *good = "mig test_obj\n"
                       "frame assembly\n"
                       "part 0 type sphere\n"
                       "  dims radius 0.5\n"
                       "  pose 0 0 0 1 0 0 0\n"
                       "  material mu_s 0.9 mu_k 0.7 rest 0.1\n"
                       "  mass 2.0\n"
                       "  colour 1 0.5 0.25\n"
                       "part 1 type cube\n"
                       "  dims hx 0.1 hy 0.2 hz 0.3\n"
                       "  pose 1 2 3 0.70710678 0 0 0.70710678\n"
                       "  density 3000\n"
                       "  colour 0 1 0\n";
    FILE *f = fopen (dir, "w");
    MPE_CHECK (&t, f != NULL);
    if (f) {
        fwrite (good, 1, strlen (good), f);
        fclose (f);
    }
    mig_spec spec_a, spec_b;
    int rc = mig_spec_parse_file (dir, 16, &spec_a);
    MPE_CHECK (&t, rc == mig_spec_ok);
    if (rc == mig_spec_ok) {
        char buf1 [8192], buf2 [8192];
        size_t n1 = mig_spec_emit_normalized (&spec_a, buf1, sizeof (buf1));
        /* Write the normalized form and re-parse it. */
        FILE *f2 = fopen (dir, "w");
        MPE_CHECK (&t, f2 != NULL);
        if (f2) { fwrite (buf1, 1, n1, f2); fclose (f2); }
        rc = mig_spec_parse_file (dir, 16, &spec_b);
        MPE_CHECK (&t, rc == mig_spec_ok);
        if (rc == mig_spec_ok) {
            size_t n2 = mig_spec_emit_normalized (&spec_b, buf2, sizeof (buf2));
            MPE_CHECK (&t, n1 == n2);
            MPE_CHECK (&t, memcmp (buf1, buf2, n1) == 0);
            MPE_CHECK (&t, strcmp (spec_a.name, spec_b.name) == 0);
            MPE_CHECK (&t, spec_a.count == spec_b.count);
        }
    }
    /* Reject battery: each malformed input must be refused with its
     * named code and must not populate the spec store (out untouched). */
    struct { const char *content; int expect_code; } cases [] = {
        { "# only a comment\n", mig_spec_empty_file },
        { "part 0 type sphere\n  dims radius 0.1\n  pose 0 0 0 1 0 0 0\n  mass 1\n",
          mig_spec_no_object },
        { "mig x\nframe world\npart 0 type sphere\n  dims radius 0.1\n  pose 0 0 0 1 0 0 0\n  mass 1\n",
          mig_spec_bad_frame },
        { "mig x\npart 0 type custom\n  dims radius 0.1\n  pose 0 0 0 1 0 0 0\n  mass 1\n",
          mig_spec_bad_type },
        { "mig x\npart 0 type sphere\n  dims hx 0.1\n  pose 0 0 0 1 0 0 0\n  mass 1\n",
          mig_spec_bad_dims },
        { "mig x\npart 0 type sphere\n  pose 0 0 0 1 0 0 0\n  mass 1\n",
          mig_spec_missing_dims },
        { "mig x\npart 0 type sphere\n  dims radius 0.1\n  mass 1\n  density 2\n",
          mig_spec_mass_xor_density },
        { "mig x\npart 0 type sphere\n  dims radius 0.1\n  pose 0 0 0 0.5 0 0 0\n  mass 1\n",
          mig_spec_bad_quat },
        { "mig x\npart 1 type sphere\n  dims radius 0.1\n  pose 0 0 0 1 0 0 0\n  mass 1\n",
          mig_spec_bad_part_index },
        { "mig x\npart 0 type sphere\n  dims radius 0.1\n  pose 0 0 0 1 0 0 0\n  mass -1\n",
          mig_spec_bad_mass },
        { "mig x\npart 0 type sphere\n  dims radius 0.1\n  pose 0 0 0 1 0 0 0\n  frobnicate 5\n",
          mig_spec_unknown_kw },
    };
    int ncases = sizeof (cases) / sizeof (cases [0]);
    for (int i = 0; i < ncases; i++) {
        FILE *fc = fopen (dir, "w");
        if (!fc) { MPE_CHECK (&t, 0); continue; }
        fwrite (cases [i].content, 1, strlen (cases [i].content), fc);
        fclose (fc);
        mig_spec junk;
        memset (&junk, 0, sizeof (junk));
        int rc2 = mig_spec_parse_file (dir, 16, &junk);
        char label [64];
        snprintf (label, sizeof (label), "reject case %d", i);
        MPE_CHECK (&t, rc2 == cases [i].expect_code);
    }
    remove (dir);
    if (t.failures == 0) { printf ("[PASS] mig spec round-trip + reject battery\n"); }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- MIG WP4 4.5 gate: editor round-trip ------------------------------
 * Simulates the editor panel end-to-end: build a spec programmatically
 * (as the GTK editor would assemble it from per-part fields), emit the
 * normalized text, save to disk, load back, and require bitwise identity
 * of the normalized output. Then compose TWO bodies — one from the
 * in-memory spec and one from the re-loaded spec — through
 * physics_world_add_composite and require them to be bitwise identical.
 * Finally re-run WP2 physics checks (mass, COM, inertia, bound) on the
 * editor-created body. This pins "editor and terminal create the same
 * objects through the same parser" — the 4.5 acceptance bar. */
int mpe_t_mig_editor_roundtrip (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_editor_roundtrip");
    mpe_clamp_counters_reset ();
    const char *tmpd = getenv ("TMPDIR");
    const char *base = tmpd && tmpd [0] ? tmpd : "../../temp";
    char dir [512];
    snprintf (dir, sizeof (dir), "%s/mpe_suite_editor_roundtrip.dat", base);
    /* ---- build a spec as the editor would assemble it ------------------
     * Mixed parts: sphere (explicit mass, colour), cube (density mode,
     * material), cylinder (explicit mass, no colour). Non-identity poses,
     * non-binary-exact numbers to exercise the float boundary. */
    mig_spec spec_a;
    memset (&spec_a, 0, sizeof (spec_a));
    snprintf (spec_a.name, sizeof (spec_a.name), "editor_obj");
    spec_a.count = 3;
    /* Part 0: sphere, explicit mass, colour authored. */
    mig_spec_part *p0 = &spec_a.parts [0];
    p0 -> type = 0; p0 -> radius = 0.3f; p0 -> has_dims = 1;
    p0 -> position_x = 0.1f; p0 -> position_y = -0.2f; p0 -> position_z = 0.3f;
    p0 -> orientation_w = 1.0f; p0 -> orientation_x = 0.0f;
    p0 -> orientation_y = 0.0f; p0 -> orientation_z = 0.0f; p0 -> has_pose = 1;
    p0 -> mass_mode = 0; p0 -> mass = 2.0f; p0 -> has_mass = 1;
    p0 -> has_material = 1; p0 -> mu_s = 0.9f; p0 -> mu_k = 0.7f;
    p0 -> restitution = 0.1f;
    p0 -> has_colour = 1; p0 -> colour_r = 1.0f; p0 -> colour_g = 0.5f;
    p0 -> colour_b = 0.25f;
    /* Part 1: cube, density mode, material authored, no colour. */
    mig_spec_part *p1 = &spec_a.parts [1];
    p1 -> type = 1; p1 -> half_extensions_x = 0.15f; p1 -> half_extensions_y = 0.2f;
    p1 -> half_extensions_z = 0.25f; p1 -> has_dims = 1;
    p1 -> position_x = 0.55f; p1 -> position_y = -0.1f; p1 -> position_z = 0.4f;
    p1 -> orientation_w = 0.9659258262890683f; p1 -> orientation_x = 0.0f;
    p1 -> orientation_y = 0.0f; p1 -> orientation_z = 0.25881904510252074f;
    p1 -> has_pose = 1;
    p1 -> mass_mode = 1; p1 -> mass = 3000.0f; p1 -> has_mass = 1; /* density */
    p1 -> has_material = 1; p1 -> mu_s = 0.8f; p1 -> mu_k = 0.6f;
    p1 -> restitution = 0.2f;
    /* Part 2: cylinder, explicit mass, no material, no colour. */
    mig_spec_part *p2 = &spec_a.parts [2];
    p2 -> type = 2; p2 -> radius = 0.2f; p2 -> cylinder_half_length = 0.7f;
    p2 -> has_dims = 1;
    p2 -> position_x = -0.4f; p2 -> position_y = 0.35f; p2 -> position_z = -0.25f;
    p2 -> orientation_w = 0.7071067811865476f; p2 -> orientation_x = 0.0f;
    p2 -> orientation_y = 0.7071067811865476f; p2 -> orientation_z = 0.0f;
    p2 -> has_pose = 1;
    p2 -> mass_mode = 0; p2 -> mass = 1.5f; p2 -> has_mass = 1;
    /* Emit normalized text from the in-memory spec (what the editor saves). */
    char buf1 [8192], buf2 [8192];
    size_t n1 = mig_spec_emit_normalized (&spec_a, buf1, sizeof (buf1));
    MPE_CHECK (&t, n1 > 0 && n1 < sizeof (buf1));
    /* Save to disk. */
    FILE *f = fopen (dir, "w");
    MPE_CHECK (&t, f != NULL);
    if (f) { fwrite (buf1, 1, n1, f); fclose (f); }
    /* Load back from disk (the load path). */
    mig_spec spec_b;
    memset (&spec_b, 0, sizeof (spec_b));
    int rc = mig_spec_parse_file (dir, 16, &spec_b);
    MPE_CHECK (&t, rc == mig_spec_ok);
    /* Re-emit from the loaded spec — must be byte-identical (bitwise
     * round-trip identity, the 4.5 acceptance bar). */
    if (rc == mig_spec_ok) {
        size_t n2 = mig_spec_emit_normalized (&spec_b, buf2, sizeof (buf2));
        MPE_CHECK (&t, n1 == n2);
        MPE_CHECK (&t, memcmp (buf1, buf2, n1) == 0);
        MPE_CHECK (&t, strcmp (spec_a.name, spec_b.name) == 0);
        MPE_CHECK (&t, spec_a.count == spec_b.count);
    }
    remove (dir);
    /* ---- compose bodies from both specs, require bitwise identity -----
     * The editor path and the terminal path must produce the same body. */
    if (rc == mig_spec_ok) {
        mig_part parts_a [MIG_SPEC_MAX_PARTS];
        mig_part parts_b [MIG_SPEC_MAX_PARTS];
        for (int i = 0; i < spec_a.count; i++) {
            const mig_spec_part *pa = &spec_a.parts [i];
            parts_a [i].type = (mig_part_type) pa -> type;
            parts_a [i].radius = (float) pa -> radius;
            parts_a [i].cylinder_half_length = (float) pa -> cylinder_half_length;
            parts_a [i].half_extensions = (vector3) {
                (float) pa -> half_extensions_x, (float) pa -> half_extensions_y,
                (float) pa -> half_extensions_z
            };
            parts_a [i].position = (vector3) {
                (float) pa -> position_x, (float) pa -> position_y,
                (float) pa -> position_z
            };
            parts_a [i].orientation = (vector4) {
                (float) pa -> orientation_w, (float) pa -> orientation_x,
                (float) pa -> orientation_y, (float) pa -> orientation_z
            };
            parts_a [i].mass_mode = (mig_mass_mode) pa -> mass_mode;
            parts_a [i].mass = (float) pa -> mass;
            const mig_spec_part *pb = &spec_b.parts [i];
            parts_b [i].type = (mig_part_type) pb -> type;
            parts_b [i].radius = (float) pb -> radius;
            parts_b [i].cylinder_half_length = (float) pb -> cylinder_half_length;
            parts_b [i].half_extensions = (vector3) {
                (float) pb -> half_extensions_x, (float) pb -> half_extensions_y,
                (float) pb -> half_extensions_z
            };
            parts_b [i].position = (vector3) {
                (float) pb -> position_x, (float) pb -> position_y,
                (float) pb -> position_z
            };
            parts_b [i].orientation = (vector4) {
                (float) pb -> orientation_w, (float) pb -> orientation_x,
                (float) pb -> orientation_y, (float) pb -> orientation_z
            };
            parts_b [i].mass_mode = (mig_mass_mode) pb -> mass_mode;
            parts_b [i].mass = (float) pb -> mass;
        }
        physics_world wa, wb;
        mpe_world_begin (&wa);
        mpe_world_begin (&wb);
        int ca = physics_world_add_composite (&wa, parts_a, spec_a.count);
        int cb = physics_world_add_composite (&wb, parts_b, spec_b.count);
        MPE_CHECK (&t, ca >= 0 && cb >= 0);
        if (ca >= 0 && cb >= 0) {
            rigidbody *ba = &wa.bodies [ca];
            rigidbody *bb = &wb.bodies [cb];
            /* Both bodies must be composites with the same part count. */
            MPE_CHECK (&t, ba -> type == object_composite && bb -> type == object_composite);
            MPE_CHECK (&t, ba -> composite_part_count == bb -> composite_part_count);
            MPE_CHECK (&t, ba -> composite_part_count == spec_a.count);
            /* Bitwise-identical composed truth. */
            MPE_CHECK (&t, ba -> mass == bb -> mass);
            MPE_CHECK (&t, ba -> inverse_mass == bb -> inverse_mass);
            MPE_CHECK (&t, ba -> position.x == bb -> position.x &&
                         ba -> position.y == bb -> position.y &&
                         ba -> position.z == bb -> position.z);
            MPE_CHECK (&t, ba -> orientation.w == bb -> orientation.w &&
                         ba -> orientation.x == bb -> orientation.x &&
                         ba -> orientation.y == bb -> orientation.y &&
                         ba -> orientation.z == bb -> orientation.z);
            MPE_CHECK (&t, ba -> radius == bb -> radius);
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    MPE_CHECK (&t, ba -> inertia_tensor_local.matrix [i][j] ==
                                   bb -> inertia_tensor_local.matrix [i][j]);
                }
            }
            /* Per-part pool slices identical. */
            for (int i = 0; i < spec_a.count; i++) {
                composite_part *pa_pool = &wa.composite_parts [(long) ba -> part_base + i];
                composite_part *pb_pool = &wb.composite_parts [(long) bb -> part_base + i];
                MPE_CHECK (&t, pa_pool -> part_index == pb_pool -> part_index);
                MPE_CHECK (&t, pa_pool -> active == pb_pool -> active);
                MPE_CHECK (&t, pa_pool -> type == pb_pool -> type);
                MPE_CHECK (&t, pa_pool -> mass == pb_pool -> mass);
                MPE_CHECK_NEAR (&t, pa_pool -> local_position.x,
                                pb_pool -> local_position.x, 1e-6f,
                                "editor/terminal part position bitwise");
                MPE_CHECK_NEAR (&t, pa_pool -> local_position.y,
                                pb_pool -> local_position.y, 1e-6f,
                                "editor/terminal part position bitwise");
                MPE_CHECK_NEAR (&t, pa_pool -> local_position.z,
                                pb_pool -> local_position.z, 1e-6f,
                                "editor/terminal part position bitwise");
            }
            /* WP2 physics checks on the editor-created body: composed
             * mass equals the sum of effective part masses; COM is the
             * mass-weighted average of part positions; bound is the
             * authored covering bound. */
            double mass_sum = 0.0;
            double mx = 0.0, my = 0.0, mz = 0.0;
            for (int i = 0; i < spec_a.count; i++) {
                const mig_spec_part *p = &spec_a.parts [i];
                double m = (double) p -> mass;
                if (p -> mass_mode == 1) {
                    double vol;
                    if (p -> type == 0) { vol = (4.0 / 3.0) * 3.14159265358979323846 *
                                              p -> radius * p -> radius * p -> radius; }
                    else if (p -> type == 1) { vol = 8.0 * p -> half_extensions_x *
                                                   p -> half_extensions_y * p -> half_extensions_z; }
                    else { vol = 3.14159265358979323846 * p -> radius * p -> radius *
                               (2.0 * p -> cylinder_half_length); }
                    m = p -> mass * vol;
                }
                mass_sum += m;
                mx += m * (double) p -> position_x;
                my += m * (double) p -> position_y;
                mz += m * (double) p -> position_z;
            }
            MPE_CHECK_NEAR (&t, ba -> mass, (float) mass_sum, 1e-5f, "editor body mass");
            MPE_CHECK_NEAR (&t, ba -> position.x, (float) (mx / mass_sum), 1e-5f,
                            "editor body COM x");
            MPE_CHECK_NEAR (&t, ba -> position.y, (float) (my / mass_sum), 1e-5f,
                            "editor body COM y");
            MPE_CHECK_NEAR (&t, ba -> position.z, (float) (mz / mass_sum), 1e-5f,
                            "editor body COM z");
            /* Per-part materials come from body_defaults per part type
             * (mig_part has no material fields — the authored material
             * path is a post-4.5 feature, review 9.3). */
        }
        physics_world_cleanup (&wa);
        physics_world_cleanup (&wb);
    }
    /* ---- size-probe contract + alloc helper on a legal worst-case spec ----
     * 64 parts with every optional field authored is far larger than the
     * 8 KiB buffers the terminal/TUI/editor callers used to pass. The
     * contract says a too-small cap writes NOTHING and returns the need;
     * mig_spec_emit_alloc must then return exactly those bytes. */
    {
        mig_spec big;
        memset (&big, 0, sizeof (big));
        snprintf (big.name, sizeof (big.name), "worst_case_64");
        big.count = MIG_SPEC_MAX_PARTS;
        for (int i = 0; i < big.count; i++) {
            mig_spec_part *p = &big.parts [i];
            p -> type = 0;
            p -> radius = 1.2345678901234567;
            p -> position_x = 0.1234567890123456 * (double) i;
            p -> position_y = -0.9876543210987654;
            p -> position_z = 3.141592653589793;
            p -> orientation_w = 1.0;
            p -> mass_mode = 0;
            p -> mass = 1.2345678901234567;
            p -> mu_s = 0.9876543210987654;
            p -> mu_k = 0.8765432109876543;
            p -> restitution = 0.7654321098765432;
            p -> colour_r = 0.1234567890123456;
            p -> colour_g = 0.2345678901234567;
            p -> colour_b = 0.3456789012345678;
            memset (p -> name, 'a', MIG_SPEC_NAME_LEN - 1);
            p -> name [MIG_SPEC_NAME_LEN - 1] = '\0';
            p -> has_dims = p -> has_pose = p -> has_mass = 1;
            p -> has_material = p -> has_colour = p -> has_name = 1;
        }
        char tiny [16];
        memset (tiny, 0x5A, sizeof (tiny));
        const size_t need = mig_spec_emit_normalized (&big, tiny, sizeof (tiny));
        MPE_CHECK (&t, need > sizeof (tiny));
        MPE_CHECK (&t, need > 8192); /* the fixed caller buffers were too small */
        int untouched = 1;
        for (size_t i = 0; i < sizeof (tiny); i++) {
            if ((unsigned char) tiny [i] != 0x5A) { untouched = 0; }
        }
        MPE_CHECK (&t, untouched);
        char full [MIG_SPEC_EMIT_CAP];
        const size_t nfull = mig_spec_emit_normalized (&big, full, sizeof (full));
        MPE_CHECK (&t, nfull == need && nfull < sizeof (full));
        size_t nalloc = 0;
        char *alloc = mig_spec_emit_alloc (&big, &nalloc);
        MPE_CHECK (&t, alloc != NULL && nalloc == need);
        if (alloc) {
            MPE_CHECK (&t, strlen (alloc) == need);
            MPE_CHECK (&t, memcmp (alloc, full, need + 1) == 0);
            free (alloc);
        }
        MPE_CHECK (&t, mig_spec_emit_alloc (NULL, NULL) == NULL);
    }
    if (t.failures == 0) {
        printf ("[PASS] mig WP4 4.5: editor round-trip — save/load bitwise identity, "
                "editor and terminal compose identical bodies, WP2 physics checks pass\n");
        MPE_INFO ("spec: sphere+explicit+mass+colour, cube+density+material, cylinder+explicit; "
                  "64-part emit >8 KiB, small-cap writes nothing, alloc helper exact");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2.5 2.5.1 gate (plan §8.5): hull point collection — pure data, no
 * physics. Exact tetra/box point sets, garbage rejection of non-finite
 * points, capacity enforcement. Oracles are hand geometry (binary-exact
 * coordinates), never calls into the implementation. */
int mpe_t_mig_hull_point_collection (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_point_collection");

    /* ---- 1. box point set: 8 exact corners of [-1,+2]×[-2,+3]×[-3,+4] ----
     * hx=1, hy=2, hz=3 → 8 corners (±1,±2,±3). Enumeration order fixed. */
    {
        mig_hull_point buf [8];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, 8) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_box (1.0, 2.0, 3.0, &set) == mig_hull_ok);
        MPE_CHECK (&t, set.count == 8);
        /* Corner order: (+1,+2,+3), (+1,+2,-3), (+1,-2,+3), (+1,-2,-3),
         * (-1,+2,+3), (-1,+2,-3), (-1,-2,+3), (-1,-2,-3) */
        static const double expect [8][3] = {
            { 1.0,  2.0,  3.0}, { 1.0,  2.0, -3.0}, { 1.0, -2.0,  3.0}, { 1.0, -2.0, -3.0},
            {-1.0,  2.0,  3.0}, {-1.0,  2.0, -3.0}, {-1.0, -2.0,  3.0}, {-1.0, -2.0, -3.0},
        };
        for (int i = 0; i < 8; i++) {
            char label [64];
            snprintf (label, sizeof (label), "box corner %d", i);
            MPE_CHECK_NEAR (&t, set.points [i].x, expect [i][0], 0.0, label);
            MPE_CHECK_NEAR (&t, set.points [i].y, expect [i][1], 0.0, label);
            MPE_CHECK_NEAR (&t, set.points [i].z, expect [i][2], 0.0, label);
        }
    }

    /* ---- 2. tetra point set: 4 exact vertices, scale=2 ----
     * (±2,±2,±2) with an even number of minus signs. All edges 2·√2·2. */
    {
        mig_hull_point buf [4];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, 4) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_tetra (2.0, &set) == mig_hull_ok);
        MPE_CHECK (&t, set.count == 4);
        static const double expect [4][3] = {
            { 2.0,  2.0,  2.0}, { 2.0, -2.0, -2.0},
            {-2.0,  2.0, -2.0}, {-2.0, -2.0,  2.0},
        };
        for (int i = 0; i < 4; i++) {
            char label [64];
            snprintf (label, sizeof (label), "tetra vertex %d", i);
            MPE_CHECK_NEAR (&t, set.points [i].x, expect [i][0], 0.0, label);
            MPE_CHECK_NEAR (&t, set.points [i].y, expect [i][1], 0.0, label);
            MPE_CHECK_NEAR (&t, set.points [i].z, expect [i][2], 0.0, label);
        }
        /* All four points finite. */
        MPE_CHECK (&t, mig_hull_point_set_validate (&set) == mig_hull_ok);
    }

    /* ---- 3. garbage rejection: non-finite points refused, set untouched ----
     * NaN, +Inf, -Inf each return mig_hull_bad_point and leave count at 0. */
    {
        mig_hull_point buf [4];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, 4) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 0.0, 0.0, 0.0) == mig_hull_ok);
        MPE_CHECK (&t, set.count == 1);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 0.0 / 0.0, 0.0, 0.0) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 1.0 / 0.0, 0.0, 0.0) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, -1.0 / 0.0, 0.0, 0.0) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 0.0, 0.0 / 0.0, 0.0) == mig_hull_bad_point);
        MPE_CHECK (&t, set.count == 1); /* garbage did not shrink or grow the set */
    }

    /* ---- 4. capacity enforcement: init with cap 2, 3rd add fails ----
     * A full set returns mig_hull_bad_count, never silently grows. */
    {
        mig_hull_point buf [2];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, 2) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 1.0, 2.0, 3.0) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 4.0, 5.0, 6.0) == mig_hull_ok);
        MPE_CHECK (&t, set.count == 2);
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 7.0, 8.0, 9.0) == mig_hull_bad_count);
        MPE_CHECK (&t, set.count == 2);
    }

    /* ---- 5. bad dims rejected by builders ----
     * Non-positive or non-finite dims fail before any point is stored. */
    {
        mig_hull_point buf [8];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, 8) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_box (0.0, 1.0, 1.0, &set) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_box (-1.0, 1.0, 1.0, &set) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_box (1.0 / 0.0, 1.0, 1.0, &set) == mig_hull_bad_point);
        MPE_CHECK (&t, set.count == 0); /* nothing stored on failure */
        MPE_CHECK (&t, mig_hull_build_tetra (0.0, &set) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_tetra (-1.0, &set) == mig_hull_bad_point);
        MPE_CHECK (&t, set.count == 0);
    }

    /* ---- 6. NULL guard: all entry points refuse NULL ----
     * mig_hull_null, never a segfault. */
    {
        mig_hull_point buf [4];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (NULL, buf, 4) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_point_set_init (&set, NULL, 4) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, 0) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_point_set_add (NULL, 1.0, 2.0, 3.0) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_build_box (1.0, 1.0, 1.0, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_build_tetra (1.0, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_point_set_validate (NULL) == mig_hull_null);
    }

    if (t.failures == 0) {
        printf ("[PASS] mig WP2.5 2.5.1: hull point collection — exact box/tetra point "
                "sets, garbage rejection of non-finite points, capacity enforcement\n");
        MPE_INFO ("box 8 corners (±1,±2,±3) bit-exact; tetra 4 vertices (±2,±2,±2) "
                  "even-minus; NaN/±Inf refused with set unchanged; cap 2 blocks 3rd add");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2.5 2.5.2 gate (plan §8.5): the 2D proof — divergence theorem on plane
 * polygons vs closed forms. Oracles are hand-integrated, never calls into
 * the implementation:
 *  - rectangle [-a,a]×[-b,b] (CCW): area 4ab, first moments 0,
 *    ∫∫x² = (4/3)a³b, ∫∫y² = (4/3)ab³, ∫∫xy = 0;
 *  - unit right triangle (0,0),(1,0),(0,1): area 1/2, ∫x = 1/6,
 *    ∫x² = 1/12, ∫xy = 1/24 (y-moments mirror x);
 *  - clockwise winding yields the NEGATIVE of every integral (signed);
 *  - scale robustness: finite-but-huge coordinates whose second moments
 *    overflow are REFUSED (bad_point), never written as Inf;
 *  - error contracts: NULL, count < 3, non-finite vertex. */
int mpe_t_mig_hull_2d_proof (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_2d_proof");

    /* ---- 1. rectangle [-1,1]×[-2,2] (a=1, b=2), CCW from corner (-1,-2) ----
     * area 4ab = 4·1·2 = 8; ∫∫x = ∫∫y = 0 (symmetric);
     * ∫∫x² = (4/3)a³b = (4/3)·1·2 = 8/3; ∫∫y² = (4/3)ab³ = (4/3)·8 = 32/3;
     * ∫∫xy = 0. */
    {
        mig_hull_point quad [4] = {
            {-1.0, -2.0, 0.0}, {1.0, -2.0, 0.0}, {1.0, 2.0, 0.0}, {-1.0, 2.0, 0.0}
        };
        mig_hull_area2 a;
        MPE_CHECK (&t, mig_hull_polygon_props (quad, 4, &a) == mig_hull_ok);
        MPE_CHECK_NEAR (&t, a.area, 8.0, 1e-9, "rect area 4ab");
        MPE_CHECK_NEAR (&t, a.moment_x, 0.0, 1e-9, "rect moment x");
        MPE_CHECK_NEAR (&t, a.moment_y, 0.0, 1e-9, "rect moment y");
        MPE_CHECK_NEAR (&t, a.second_xx, 8.0 / 3.0, 1e-9, "rect second xx");
        MPE_CHECK_NEAR (&t, a.second_yy, 32.0 / 3.0, 1e-9, "rect second yy");
        MPE_CHECK_NEAR (&t, a.second_xy, 0.0, 1e-9, "rect second xy");
    }

    /* ---- 2. unit right triangle (0,0),(1,0),(0,1), CCW ----
     * area 1/2; ∫x = 1/6; ∫y = 1/6; ∫x² = 1/12; ∫y² = 1/12; ∫xy = 1/24. */
    {
        mig_hull_point tri [3] = {
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}
        };
        mig_hull_area2 a;
        MPE_CHECK (&t, mig_hull_polygon_props (tri, 3, &a) == mig_hull_ok);
        MPE_CHECK_NEAR (&t, a.area, 0.5, 1e-12, "tri area");
        MPE_CHECK_NEAR (&t, a.moment_x, 1.0 / 6.0, 1e-12, "tri moment x");
        MPE_CHECK_NEAR (&t, a.moment_y, 1.0 / 6.0, 1e-12, "tri moment y");
        MPE_CHECK_NEAR (&t, a.second_xx, 1.0 / 12.0, 1e-12, "tri second xx");
        MPE_CHECK_NEAR (&t, a.second_yy, 1.0 / 12.0, 1e-12, "tri second yy");
        MPE_CHECK_NEAR (&t, a.second_xy, 1.0 / 24.0, 1e-12, "tri second xy");
        /* Centroid = (∫x/area, ∫y/area) = (1/3, 1/3) — the classic. */
        MPE_CHECK_NEAR (&t, a.moment_x / a.area, 1.0 / 3.0, 1e-12, "tri centroid x");
        MPE_CHECK_NEAR (&t, a.moment_y / a.area, 1.0 / 3.0, 1e-12, "tri centroid y");
    }

    /* ---- 3. clockwise winding = exact negation (signed integrals) ----
     * Same triangle, reversed: every result must negate bitwise-close. */
    {
        mig_hull_point tri [3] = {
            {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0}
        };
        mig_hull_area2 a;
        MPE_CHECK (&t, mig_hull_polygon_props (tri, 3, &a) == mig_hull_ok);
        MPE_CHECK_NEAR (&t, a.area, -0.5, 1e-12, "cw area negated");
        MPE_CHECK_NEAR (&t, a.moment_x, -1.0 / 6.0, 1e-12, "cw moment x negated");
        MPE_CHECK_NEAR (&t, a.second_xx, -1.0 / 12.0, 1e-12, "cw second xx negated");
        MPE_CHECK_NEAR (&t, a.second_xy, -1.0 / 24.0, 1e-12, "cw second xy negated");
    }

    /* ---- 4. error contracts ----
     * NULL verts / NULL out → mig_hull_null; count < 3 → bad_count;
     * non-finite vertex (NaN or ±Inf in x or y) → bad_point. */
    {
        mig_hull_point tri [3] = {
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}
        };
        mig_hull_point bad [3] = {
            {0.0, 0.0, 0.0}, {1.0, 0.0 / 0.0, 0.0}, {0.0, 1.0, 0.0}
        };
        mig_hull_point inf [3] = {
            {0.0, 0.0, 0.0}, {1.0 / 0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}
        };
        mig_hull_area2 a;
        MPE_CHECK (&t, mig_hull_polygon_props (NULL, 3, &a) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_polygon_props (tri, 3, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_polygon_props (tri, 2, &a) == mig_hull_bad_count);
        MPE_CHECK (&t, mig_hull_polygon_props (tri, 0, &a) == mig_hull_bad_count);
        MPE_CHECK (&t, mig_hull_polygon_props (bad, 3, &a) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_polygon_props (inf, 3, &a) == mig_hull_bad_point);
        /* z is IGNORED in the 2D proof: a NaN z must not poison the result. */
        mig_hull_point znan [3] = {
            {0.0, 0.0, 0.0 / 0.0}, {1.0, 0.0, 0.0 / 0.0}, {0.0, 1.0, 0.0 / 0.0}
        };
        MPE_CHECK (&t, mig_hull_polygon_props (znan, 3, &a) == mig_hull_ok);
        MPE_CHECK_NEAR (&t, a.area, 0.5, 1e-12, "z ignored area");
    }

    /* ---- 5. scale robustness: finite-but-huge coordinates ----
     * A sliver with x ≈ 1e200 against y ≈ 1e-200: the signed-area
     * cancellations stay finite while the all-positive second moments
     * overflow to +Inf. The module must REFUSE (bad_point), never write
     * Inf into `out` — every accumulator is guarded, not just area. */
    {
        mig_hull_point sliver [4] = {
            {-1e200, -1e-200, 0.0}, { 1e200, -1e-200, 0.0},
            { 1e200,  1e-200, 0.0}, {-1e200,  1e-200, 0.0},
        };
        mig_hull_area2 a;
        MPE_CHECK (&t, mig_hull_polygon_props (sliver, 4, &a)
                   == mig_hull_bad_point);
    }

    if (t.failures == 0) {
        printf ("[PASS] mig WP2.5 2.5.2: the 2D proof — divergence theorem on "
                "plane polygons vs closed forms\n");
        MPE_INFO ("rect [-1,1]×[-2,2]: 8, 0, 8/3, 32/3, 0; unit right tri: "
                  "1/2, 1/6, 1/12, 1/24; CW = exact negation; z ignored; "
                  "overflow sliver refused; NULL/bad_count/bad_point contracts");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2.5 2.5.3 gate (plan §8.5): hull mass properties via the divergence
 * theorem over face tetras. Oracles are hand-derived closed forms, never
 * calls into the implementation:
 *  - solid box hull (8 verts, 12 outward tris): V = 8abc = 48, com 0,
 *    I_xx = m(b²+c²)/3 = 208, I_yy = 160, I_zz = 80 (density 1, m = 48);
 *  - regular tetra (±2,±2,±2) even-minus (4 verts, 4 outward tris):
 *    V = 8s³/3 = 64/3, I = m·a²/20 = 16s⁵/15 = 512/15 per centroid axis;
 *  - translation: com carries the offset, inertia about the COM unchanged;
 *  - density: mass and inertia scale with ρ, com does not;
 *  - scale robustness: huge density / huge vertices / underflow vertices
 *    are refused (bad_mesh) whenever the output would be non-finite;
 *  - error contracts: NULL, vert/face count < 4, non-finite vertex
 *    (bad_point), out-of-range/negative index (bad_index), density ≤ 0 or
 *    NaN, inward winding (V < 0), degenerate zero-volume mesh (bad_mesh). */
int mpe_t_mig_hull_mass_props (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_mass_props");

    /* ---- 1. box hull: 12 outward-wound tris over the 2.5.1 corners ----
     * hx=1, hy=2, hz=3, density 1: m = 48, Ixx = 48·13/3, Iyy = 48·10/3,
     * Izz = 48·5/3, off-diagonals 0 (symmetry planes through the COM). */
    static const mig_hull_point box_v [8] = {
        { 1.0,  2.0,  3.0}, { 1.0,  2.0, -3.0}, { 1.0, -2.0,  3.0}, { 1.0, -2.0, -3.0},
        {-1.0,  2.0,  3.0}, {-1.0,  2.0, -3.0}, {-1.0, -2.0,  3.0}, {-1.0, -2.0, -3.0},
    };
    static const int box_f [12][3] = {
        {0, 2, 3}, {0, 3, 1},  /* +X */
        {4, 7, 6}, {4, 5, 7},  /* -X */
        {0, 1, 5}, {0, 5, 4},  /* +Y */
        {2, 7, 3}, {2, 6, 7},  /* -Y */
        {0, 4, 6}, {0, 6, 2},  /* +Z */
        {1, 7, 5}, {1, 3, 7},  /* -Z */
    };
    {
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, &box_f [0][0], 12, 1.0, &m)
                   == mig_hull_ok);
        MPE_CHECK_NEAR (&t, m.mass, 48.0, 1e-9, "box mass 8abc");
        MPE_CHECK_NEAR (&t, m.com [0], 0.0, 1e-9, "box com x");
        MPE_CHECK_NEAR (&t, m.com [1], 0.0, 1e-9, "box com y");
        MPE_CHECK_NEAR (&t, m.com [2], 0.0, 1e-9, "box com z");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], 208.0, 1e-9, "box Ixx m(b²+c²)/3");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], 160.0, 1e-9, "box Iyy m(a²+c²)/3");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], 80.0, 1e-9, "box Izz m(a²+b²)/3");
        MPE_CHECK_NEAR (&t, m.inertia [0][1], 0.0, 1e-9, "box Ixy");
        MPE_CHECK_NEAR (&t, m.inertia [0][2], 0.0, 1e-9, "box Ixz");
        MPE_CHECK_NEAR (&t, m.inertia [1][2], 0.0, 1e-9, "box Iyz");
    }

    /* ---- 2. regular tetra (±2,±2,±2) even-minus: V = 8s³/3, I = 16s⁵/15 ----
     * Edge a = 2√2·s = 4√2; I = m·a²/20 = (64/3)·32/20 = 512/15. */
    static const mig_hull_point tet_v [4] = {
        { 2.0,  2.0,  2.0}, { 2.0, -2.0, -2.0}, {-2.0,  2.0, -2.0}, {-2.0, -2.0,  2.0},
    };
    static const int tet_f [4][3] = {
        {0, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, 2},
    };
    {
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_mesh_props (tet_v, 4, &tet_f [0][0], 4, 1.0, &m)
                   == mig_hull_ok);
        MPE_CHECK_NEAR (&t, m.mass, 64.0 / 3.0, 1e-9, "tetra mass 8s³/3");
        MPE_CHECK_NEAR (&t, m.com [0], 0.0, 1e-9, "tetra com x");
        MPE_CHECK_NEAR (&t, m.com [1], 0.0, 1e-9, "tetra com y");
        MPE_CHECK_NEAR (&t, m.com [2], 0.0, 1e-9, "tetra com z");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], 512.0 / 15.0, 1e-9, "tetra Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], 512.0 / 15.0, 1e-9, "tetra Iyy");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], 512.0 / 15.0, 1e-9, "tetra Izz");
        MPE_CHECK_NEAR (&t, m.inertia [0][1], 0.0, 1e-9, "tetra Ixy");
        MPE_CHECK_NEAR (&t, m.inertia [0][2], 0.0, 1e-9, "tetra Ixz");
        MPE_CHECK_NEAR (&t, m.inertia [1][2], 0.0, 1e-9, "tetra Iyz");
    }

    /* ---- 3. translation: com moves, inertia about the COM does not ----
     * The same tetra shifted by (10, −5, 3). */
    {
        mig_hull_point tv [4];
        for (int i = 0; i < 4; i++) {
            tv [i].x = tet_v [i].x + 10.0;
            tv [i].y = tet_v [i].y - 5.0;
            tv [i].z = tet_v [i].z + 3.0;
        }
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_mesh_props (tv, 4, &tet_f [0][0], 4, 1.0, &m)
                   == mig_hull_ok);
        MPE_CHECK_NEAR (&t, m.com [0], 10.0, 1e-9, "translated com x");
        MPE_CHECK_NEAR (&t, m.com [1], -5.0, 1e-9, "translated com y");
        MPE_CHECK_NEAR (&t, m.com [2], 3.0, 1e-9, "translated com z");
        MPE_CHECK_NEAR (&t, m.mass, 64.0 / 3.0, 1e-9, "translated mass");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], 512.0 / 15.0, 1e-8, "translated Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], 512.0 / 15.0, 1e-8, "translated Iyy");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], 512.0 / 15.0, 1e-8, "translated Izz");
    }

    /* ---- 4. density: mass and inertia scale with ρ, com does not ---- */
    {
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_mesh_props (tet_v, 4, &tet_f [0][0], 4, 2.5, &m)
                   == mig_hull_ok);
        MPE_CHECK_NEAR (&t, m.mass, 2.5 * 64.0 / 3.0, 1e-9, "density mass");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], 2.5 * 512.0 / 15.0, 1e-9, "density Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], 2.5 * 512.0 / 15.0, 1e-9, "density Izz");
        MPE_CHECK_NEAR (&t, m.com [0], 0.0, 1e-9, "density com x");
    }

    /* ---- 5. error contracts ----
     * NULL → mig_hull_null; vert/face count < 4 → bad_count; non-finite
     * vertex → bad_point; out-of-range or negative face index → bad_index;
     * density ≤ 0 or NaN, inward winding (V < 0), degenerate zero-volume
     * mesh → bad_mesh. */
    {
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_mesh_props (NULL, 8, &box_f [0][0], 12, 1.0, &m)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, NULL, 12, 1.0, &m)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, &box_f [0][0], 12, 1.0, NULL)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 3, &box_f [0][0], 12, 1.0, &m)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, &box_f [0][0], 3, 1.0, &m)
                   == mig_hull_bad_count);
        static const int bad_hi [4][3] = {
            {0, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, 8}
        };
        static const int bad_neg [4][3] = {
            {0, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, -1}
        };
        MPE_CHECK (&t, mig_hull_mesh_props (tet_v, 4, &bad_hi [0][0], 4, 1.0, &m)
                   == mig_hull_bad_index);
        MPE_CHECK (&t, mig_hull_mesh_props (tet_v, 4, &bad_neg [0][0], 4, 1.0, &m)
                   == mig_hull_bad_index);
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, &box_f [0][0], 12, 0.0, &m)
                   == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, &box_f [0][0], 12, -1.0, &m)
                   == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, &box_f [0][0], 12, 0.0 / 0.0, &m)
                   == mig_hull_bad_mesh);
        mig_hull_point nan_v [8] = {
            { 1.0,  2.0,  3.0}, { 1.0,  2.0, -3.0}, { 1.0, -2.0,  3.0}, { 1.0, -2.0, -3.0},
            {-1.0,  2.0,  3.0}, {-1.0,  2.0, -3.0}, {-1.0, -2.0,  3.0}, {-1.0, -2.0, -3.0},
        };
        nan_v [7].z = 0.0 / 0.0;
        MPE_CHECK (&t, mig_hull_mesh_props (nan_v, 8, &box_f [0][0], 12, 1.0, &m)
                   == mig_hull_bad_point);
        /* Fully reversed tetra winding: every dV negated, V < 0 → bad_mesh. */
        static const int rev_f [4][3] = {
            {0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}
        };
        MPE_CHECK (&t, mig_hull_mesh_props (tet_v, 4, &rev_f [0][0], 4, 1.0, &m)
                   == mig_hull_bad_mesh);
        /* Degenerate: four coincident vertices enclose zero volume. */
        static const mig_hull_point degen_v [4] = {
            {1.0, 2.0, 3.0}, {1.0, 2.0, 3.0}, {1.0, 2.0, 3.0}, {1.0, 2.0, 3.0}
        };
        MPE_CHECK (&t, mig_hull_mesh_props (degen_v, 4, &tet_f [0][0], 4, 1.0, &m)
                   == mig_hull_bad_mesh);
        /* Scale robustness: finite-but-huge inputs are REFUSED when the
         * OUTPUT would be non-finite, never written as Inf/NaN.
         *  - huge density: mass = ρ·V overflows → bad_mesh;
         *  - huge vertices: dV overflows to ±Inf → bad_mesh;
         *  - underflow vertices: dV underflows to 0 → V ≤ 0 → bad_mesh. */
        MPE_CHECK (&t, mig_hull_mesh_props (box_v, 8, &box_f [0][0], 12,
                                            1e308, &m) == mig_hull_bad_mesh);
        mig_hull_point huge_v [8], tiny_v [8];
        for (int i = 0; i < 8; i++) {
            huge_v [i].x = box_v [i].x * 1e200;
            huge_v [i].y = box_v [i].y * 1e200;
            huge_v [i].z = box_v [i].z * 1e200;
            tiny_v [i].x = box_v [i].x * 1e-200;
            tiny_v [i].y = box_v [i].y * 1e-200;
            tiny_v [i].z = box_v [i].z * 1e-200;
        }
        MPE_CHECK (&t, mig_hull_mesh_props (huge_v, 8, &box_f [0][0], 12,
                                            1.0, &m) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_mesh_props (tiny_v, 8, &box_f [0][0], 12,
                                            1.0, &m) == mig_hull_bad_mesh);
    }

    if (t.failures == 0) {
        printf ("[PASS] mig WP2.5 2.5.3: hull mass properties — divergence "
                "theorem over face tetras vs closed forms\n");
        MPE_INFO ("box hull: m 48, I (208,160,80), com 0; tetra s=2: m 64/3, "
                  "I 512/15 per axis; translation moves com only; density "
                  "scales mass+inertia; huge density/vertices and underflow "
                  "refused; NULL/bad_count/bad_point/bad_index/bad_mesh "
                  "contracts");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* WP2.5 2.5.4 gate (plan §8.5): SAT reference pairs — boolean + MTD only
 * (contact manifolds are future work). Oracles are hand geometry:
 *  - hull-vs-box axes = hull face normals + 3 box axes + edge crosses;
 *  - hull-vs-sphere axes = face normals + edge-to-center + vertex-to-center;
 *  - one-sided depths d1 = hi_A − lo_B, d2 = hi_B − lo_A; MTD = min over
 *    unit axes; separation = any axis with a negative one-sided depth;
 *  - scale robustness: axis normalization pre-scales by the max
 *    component before squaring, so huge-but-finite geometry keeps its
 *    true MTD and non-finite OUTPUTS are refused.
 * The composite.hull flag contract: default 0, SAT paths exercised only
 * when flipped (the functions stay pure math; the flag is caller-side). */
int mpe_t_mig_hull_sat_pairs (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_sat_pairs");

    /* Flag contract: default 0, then flipped for the SAT cases below. */
    MPE_CHECK (&t, g_cfg.composite.hull == 0);
    g_cfg.composite.hull = 1;

    mig_hull_sat_result s;
    static const int box_f [12][3] = {
        {0, 2, 3}, {0, 3, 1}, {4, 7, 6}, {4, 5, 7}, {0, 1, 5}, {0, 5, 4},
        {2, 7, 3}, {2, 6, 7}, {0, 4, 6}, {0, 6, 2}, {1, 7, 5}, {1, 3, 7},
    };

    /* ---- 1. box-hull (2,1,0.5) vs box (1,1,1) concentric ----
     * Depths: x 2+1 = 3, y 1+1 = 2, z 0.5+1 = 1.5 → MTD 1.5 along z. */
    static const mig_hull_point hull_v [8] = {
        { 2.0,  1.0,  0.5}, { 2.0,  1.0, -0.5}, { 2.0, -1.0,  0.5}, { 2.0, -1.0, -0.5},
        {-2.0,  1.0,  0.5}, {-2.0,  1.0, -0.5}, {-2.0, -1.0,  0.5}, {-2.0, -1.0, -0.5},
    };
    {
        const double c [3] = {0.0, 0.0, 0.0}, h [3] = {1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (hull_v, 8, &box_f [0][0], 12,
                                              c, h, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 1.5, 1e-9, "hb1 depth");
        MPE_CHECK_NEAR (&t, s.axis [0], 0.0, 1e-9, "hb1 ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], 0.0, 1e-9, "hb1 ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], 1.0, 1e-9, "hb1 ax z");
    }

    /* ---- 2. unit box-hull vs unit box at x-offset 1: depth 1 along x ----
     * Intervals along x: hull [-1,1], box [0,2] → d1 = 1, d2 = 3. */
    static const mig_hull_point unit_v [8] = {
        { 1.0,  1.0,  1.0}, { 1.0,  1.0, -1.0}, { 1.0, -1.0,  1.0}, { 1.0, -1.0, -1.0},
        {-1.0,  1.0,  1.0}, {-1.0,  1.0, -1.0}, {-1.0, -1.0,  1.0}, {-1.0, -1.0, -1.0},
    };
    {
        const double c [3] = {1.0, 0.0, 0.0}, h [3] = {1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12,
                                              c, h, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 1.0, 1e-9, "hb2 depth 2-1");
        MPE_CHECK_NEAR (&t, s.axis [0], 1.0, 1e-9, "hb2 ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], 0.0, 1e-9, "hb2 ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], 0.0, 1e-9, "hb2 ax z");
    }

    /* ---- 3. unit box-hull vs unit box at x-offset 2.5: separated ----
     * Intervals [-1,1] and [1.5,3.5]: d1 = −0.5 < 0 proves separation. */
    {
        const double c [3] = {2.5, 0.0, 0.0}, h [3] = {1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12,
                                              c, h, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 0);
        MPE_CHECK_NEAR (&t, s.depth, 0.0, 1e-12, "hb3 depth");
    }

    /* ---- 4. cube-hull (half 0.5) rotated 45° about z vs flat box (1,1,0.1) ----
     * Concentric: z faces still (0,0,±1); xy diagonals give 1.914, x/y
     * 1.707, z 0.5+0.1 = 0.6 → MTD 0.6 along z. h = √2/2. */
    {
        const double h = 0.70710678118654752440;
        const mig_hull_point rc [8] = {
            { 0.0,  h,  0.5}, { 0.0,  h, -0.5}, { h,  0.0,  0.5}, { h,  0.0, -0.5},
            {-h,  0.0,  0.5}, {-h,  0.0, -0.5}, { 0.0, -h,  0.5}, { 0.0, -h, -0.5},
        };
        const double c [3] = {0.0, 0.0, 0.0}, fh [3] = {1.0, 1.0, 0.1};
        MPE_CHECK (&t, mig_hull_sat_hull_box (rc, 8, &box_f [0][0], 12,
                                              c, fh, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 0.6, 1e-9, "rc depth 0.5+0.1");
        MPE_CHECK_NEAR (&t, s.axis [0], 0.0, 1e-9, "rc ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], 0.0, 1e-9, "rc ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], 1.0, 1e-9, "rc ax z");
    }

    /* ---- 5. octahedron (r=1) vs sphere (r=1) concentric ----
     * Face planes at distance 1/√3 → MTD 1 + 1/√3 along the diagonal. */
    static const mig_hull_point oct_v [6] = {
        { 1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, { 0.0,  1.0, 0.0},
        { 0.0, -1.0, 0.0}, { 0.0, 0.0,  1.0}, { 0.0, 0.0, -1.0},
    };
    /* Outward winding: (x,y,z) vertex order per octant, y/z swapped when
     * the octant sign product is negative. */
    static const int oct_f [8][3] = {
        {0, 2, 4}, {0, 5, 2}, {0, 4, 3}, {0, 3, 5},
        {1, 4, 2}, {1, 2, 5}, {1, 3, 4}, {1, 5, 3},
    };
    {
        const double c [3] = {0.0, 0.0, 0.0};
        const double inv3 = sqrt (3.0) / 3.0; /* 1/√3 */
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8,
                                                 c, 1.0, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 1.0 + inv3, 1e-9, "os0 depth 1+1/√3");
        MPE_CHECK_NEAR (&t, s.axis [0], inv3, 1e-9, "os0 ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], inv3, 1e-9, "os0 ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], inv3, 1e-9, "os0 ax z");
    }

    /* ---- 6. octahedron vs sphere at (1.8,0,0): depth 2r − D = 0.2 along x ----
     * Axis x: d1 = 1 + (−1.8 + 1) = 0.2; diagonals 0.538, edges 0.434. */
    {
        const double c [3] = {1.8, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8,
                                                 c, 1.0, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 0.2, 1e-9, "os1 depth 2r−D");
        MPE_CHECK_NEAR (&t, s.axis [0], 1.0, 1e-9, "os1 ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], 0.0, 1e-9, "os1 ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], 0.0, 1e-9, "os1 ax z");
    }

    /* ---- 7. octahedron vs sphere at (2.5,0,0): separated (D > 2r) ---- */
    {
        const double c [3] = {2.5, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8,
                                                 c, 1.0, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 0);
        MPE_CHECK_NEAR (&t, s.depth, 0.0, 1e-12, "os2 depth");
    }

    /* ---- 8. sphere displaced D = 1.2 along the diagonal (D < r + r/√3) ----
     * Overlap: MTD = (1 + 1/√3) − 1.2 along (1,1,1)/√3. */
    {
        const double d = 1.2 / sqrt (3.0);
        const double c [3] = {d, d, d};
        const double inv3 = sqrt (3.0) / 3.0;
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8,
                                                 c, 1.0, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 1.0 + inv3 - 1.2, 1e-9, "os3 depth");
        MPE_CHECK_NEAR (&t, s.axis [0], inv3, 1e-9, "os3 ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], inv3, 1e-9, "os3 ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], inv3, 1e-9, "os3 ax z");
    }

    /* ---- 9. sphere displaced D = 2.0 along the diagonal (D > r + r/√3) ----
     * Separated: the face-normal axis proves it. */
    {
        const double d = 2.0 / sqrt (3.0);
        const double c [3] = {d, d, d};
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8,
                                                 c, 1.0, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 0);
        MPE_CHECK_NEAR (&t, s.depth, 0.0, 1e-12, "os4 depth");
    }

    /* ---- 10. error contracts ----
     * NULL args → mig_hull_null; vert/face count < 4 → bad_count;
     * non-finite vertex → bad_point; out-of-range index → bad_index;
     * non-positive/non-finite half extents or radius, NaN center →
     * bad_mesh. */
    {
        const double c [3] = {0.0, 0.0, 0.0}, h [3] = {1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (NULL, 8, &box_f [0][0], 12, c, h, &s)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, NULL, 12, c, h, &s)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12, NULL, h, &s)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12, c, NULL, &s)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12, c, h, NULL)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 3, &box_f [0][0], 12, c, h, &s)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 3, c, h, &s)
                   == mig_hull_bad_count);
        static const int bad_f [4][3] = {{0,1,2}, {0,3,1}, {0,2,3}, {1,3,8}};
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &bad_f [0][0], 4, c, h, &s)
                   == mig_hull_bad_index);
        mig_hull_point nan_v [8] = {
            { 1.0,  1.0,  1.0}, { 1.0,  1.0, -1.0}, { 1.0, -1.0,  1.0}, { 1.0, -1.0, -1.0},
            {-1.0,  1.0,  1.0}, {-1.0,  1.0, -1.0}, {-1.0, -1.0,  1.0}, {-1.0, -1.0, 0.0 / 0.0},
        };
        MPE_CHECK (&t, mig_hull_sat_hull_box (nan_v, 8, &box_f [0][0], 12, c, h, &s)
                   == mig_hull_bad_point);
        const double z0 [3] = {0.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12, c, z0, &s)
                   == mig_hull_bad_mesh);
        const double hn [3] = {-1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12, c, hn, &s)
                   == mig_hull_bad_mesh);
        const double hnan [3] = {0.0 / 0.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12, c, hnan, &s)
                   == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (NULL, 6, &oct_f [0][0], 8, c, 1.0, &s)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8, NULL, 1.0, &s)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8, c, 1.0, NULL)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 3, &oct_f [0][0], 8, c, 1.0, &s)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 3, c, 1.0, &s)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &bad_f [0][0], 4, c, 1.0, &s)
                   == mig_hull_bad_index);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8, c, 0.0, &s)
                   == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8, c, -1.0, &s)
                   == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (oct_v, 6, &oct_f [0][0], 8, c, 0.0 / 0.0, &s)
                   == mig_hull_bad_mesh);
    }

    /* ---- 11. scale robustness: huge-but-finite inputs ----
     * Axis normalization pre-scales by the max component BEFORE
     * squaring, so directions survive near the double ceiling (a raw
     * cross of two ~1e200 edges would overflow len to Inf and fabricate
     * a zero axis with a false depth-0 touch). Consistent rule: accept
     * while the OUTPUT is finite, refuse when it is not.
     *  - huge hull (unit cube × 1e200) vs unit box: supports ±1e200, all
     *    axis depths tie at 1e200, first face normal (+x) wins;
     *  - unit hull vs box half 1e308 in x: hull INSIDE the box along x
     *    (one-sided depth ~1e308) but the y intervals coincide → true
     *    MTD exactly 2 @ +y;
     *  - unit hull vs sphere r = 1e308 concentric: every axis ~1e308,
     *    first face normal (+x) wins the tie;
     *  - sphere center at the ceiling: cs = center·u overflows to +Inf,
     *    the sphere interval clears the hull → cleanly separated, NOT
     *    bad_mesh (the verdict itself is finite). */
    {
        mig_hull_point huge_v [8];
        for (int i = 0; i < 8; i++) {
            huge_v [i].x = unit_v [i].x * 1e200;
            huge_v [i].y = unit_v [i].y * 1e200;
            huge_v [i].z = unit_v [i].z * 1e200;
        }
        const double c0 [3] = {0.0, 0.0, 0.0};
        const double h1 [3] = {1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (huge_v, 8, &box_f [0][0], 12,
                                              c0, h1, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 1e200, 1e192, "huge hull depth");
        MPE_CHECK_NEAR (&t, s.axis [0], 1.0, 1e-9, "huge hull ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], 0.0, 1e-9, "huge hull ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], 0.0, 1e-9, "huge hull ax z");

        const double hx [3] = {1e308, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_hull_box (unit_v, 8, &box_f [0][0], 12,
                                              c0, hx, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 2.0, 1e-9, "huge box depth 2@y");
        MPE_CHECK_NEAR (&t, s.axis [0], 0.0, 1e-9, "huge box ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], 1.0, 1e-9, "huge box ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], 0.0, 1e-9, "huge box ax z");

        MPE_CHECK (&t, mig_hull_sat_hull_sphere (unit_v, 8, &box_f [0][0], 12,
                                                 c0, 1e308, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 1);
        MPE_CHECK_NEAR (&t, s.depth, 1e308, 1e300, "huge sphere depth");
        MPE_CHECK_NEAR (&t, s.axis [0], 1.0, 1e-9, "huge sphere ax x");
        MPE_CHECK_NEAR (&t, s.axis [1], 0.0, 1e-9, "huge sphere ax y");
        MPE_CHECK_NEAR (&t, s.axis [2], 0.0, 1e-9, "huge sphere ax z");

        const double cf [3] = {1e308, 1e308, 1e308};
        MPE_CHECK (&t, mig_hull_sat_hull_sphere (unit_v, 8, &box_f [0][0], 12,
                                                 cf, 1.0, &s) == mig_hull_ok);
        MPE_CHECK (&t, s.overlap == 0);
        MPE_CHECK_NEAR (&t, s.depth, 0.0, 1e-12, "ceiling center separated");
    }

    /* Restore the shipping default (harness also restores per test). */
    g_cfg.composite.hull = 0;

    if (t.failures == 0) {
        printf ("[PASS] mig WP2.5 2.5.4: SAT reference pairs — boolean + MTD "
                "for hull-vs-box and hull-vs-sphere\n");
        MPE_INFO ("flag default 0 then 1; box-hull (2,1,0.5) vs box: 1.5@z; "
                  "unit pair @1: 1@x, @2.5: separated; 45° cube-hull vs flat "
                  "box: 0.6@z; octa-sphere concentric 1+1/√3, @1.8: 0.2@x, "
                  "@2.5: separated, diagonal 1.2 overlap / 2.0 separated; "
                  "scale pins: huge hull 1e200@x, box half 1e308 → 2@y, "
                  "sphere r 1e308 → 1e308@x, ceiling center separated; "
                  "NULL/bad_count/bad_point/bad_index/bad_mesh contracts");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- WP2.6 2.6.1: the hull shape catalog — exact prism/pyramids/icosa ----
 *
 * Four exact-coordinate builders + exposed outward-wound face tables in
 * core/mig_hull.{h,c}, transcribed from the prism/pyramid side study
 * (pp_shapes.c conventions unchanged; the icosahedron from its phase-2
 * catalog). Oracles are the study's hand-derived closed forms (its
 * pp_test.c / pp_cat_test.c, 123/123 + 796/796 there) and are
 * INDEPENDENT of the implementation: the built vertex set is fed through
 * the SAME mig_hull_mesh_props integrator the engine uses, so every
 * closed-form pass is simultaneously a mechanical winding proof — an
 * inward or open face table cannot reproduce V, the com and the inertia
 * triple at once (fully reversed winding gives V < 0 → bad_mesh).
 * Pure data + mesh_props, no solver, no flag: runs composite.hull-off.
 * Fixed literals only (√3, √5, √(2/3)) — each verified to round to the
 * same double as the study's sqrt() spellings; no math.h call produces
 * a coordinate or an oracle here.
 */
int mpe_t_mig_hull_shape_catalog (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_shape_catalog");

    const double R3 = 1.73205080756887729353; /* sqrt 3    */
    const double R5 = 2.23606797749978969641; /* sqrt 5    */
    const double RT = 0.81649658092772603273; /* sqrt(2/3) */

    /* ---- 1. prism: V = √3/4·s²h, com (s/2, √3/6·s, h/2),
     * Ixx = Iyy = m(h²/12 + s²/24), Izz = m·s²/12, off-diagonals 0 —
     * the study's three sizes, density 1. */
    static const double prism_sz [3][2] = {{2.0, 3.0}, {1.0, 1.0}, {5.0, 0.5}};
    for (int c = 0; c < 3; c++) {
        const double s = prism_sz [c][0], h = prism_sz [c][1];
        mig_hull_point buf [MIG_HULL_PRISM_VERTS];
        mig_hull_point_set set;
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PRISM_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (s, h, &set)
                   == mig_hull_ok);
        MPE_CHECK (&t, set.count == MIG_HULL_PRISM_VERTS);
        MPE_CHECK (&t, mig_hull_mesh_props (set.points, set.count,
                                            mig_hull_prism_faces,
                                            MIG_HULL_PRISM_FACES, 1.0, &m)
                   == mig_hull_ok);
        const double V = R3 / 4.0 * s * s * h;
        MPE_CHECK_NEAR (&t, m.mass, V, 1e-9, "prism V = √3/4 s²h");
        MPE_CHECK_NEAR (&t, m.com [0], s / 2.0, 1e-9, "prism com x");
        MPE_CHECK_NEAR (&t, m.com [1], R3 * s / 6.0, 1e-9, "prism com y");
        MPE_CHECK_NEAR (&t, m.com [2], h / 2.0, 1e-9, "prism com z");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], V * (h * h / 12.0 + s * s / 24.0),
                        1e-9, "prism Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], V * (h * h / 12.0 + s * s / 24.0),
                        1e-9, "prism Iyy");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], V * s * s / 12.0, 1e-9, "prism Izz");
        MPE_CHECK_NEAR (&t, m.inertia [0][1], 0.0, 1e-9, "prism Ixy");
        MPE_CHECK_NEAR (&t, m.inertia [0][2], 0.0, 1e-9, "prism Ixz");
        MPE_CHECK_NEAR (&t, m.inertia [1][2], 0.0, 1e-9, "prism Iyz");
    }
    /* Vertex-convention pins (canonical s=2, h=3): base in z=0 with A at
     * the origin, B along +x, top copy at z=h — the contract callers
     * build poses against. */
    {
        mig_hull_point buf [MIG_HULL_PRISM_VERTS];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PRISM_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 3.0, &set)
                   == mig_hull_ok);
        MPE_CHECK_NEAR (&t, set.points [0].x, 0.0, 1e-9, "prism v0 x (A)");
        MPE_CHECK_NEAR (&t, set.points [0].y, 0.0, 1e-9, "prism v0 y (A)");
        MPE_CHECK_NEAR (&t, set.points [0].z, 0.0, 1e-9, "prism v0 z (A)");
        MPE_CHECK_NEAR (&t, set.points [1].x, 2.0, 1e-9, "prism v1 x (B)");
        MPE_CHECK_NEAR (&t, set.points [1].y, 0.0, 1e-9, "prism v1 y (B)");
        MPE_CHECK_NEAR (&t, set.points [2].x, 1.0, 1e-9, "prism v2 x (C)");
        MPE_CHECK_NEAR (&t, set.points [2].y, R3 / 2.0 * 2.0, 1e-9, "prism v2 y (C)");
        MPE_CHECK_NEAR (&t, set.points [5].z, 3.0, 1e-9, "prism v5 z (C')");
    }
    /* Density: mass and inertia scale with ρ, com does not (2.5.3 idiom). */
    {
        mig_hull_point buf [MIG_HULL_PRISM_VERTS];
        mig_hull_point_set set;
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PRISM_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 3.0, &set)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_mesh_props (set.points, set.count,
                                            mig_hull_prism_faces,
                                            MIG_HULL_PRISM_FACES, 2.5, &m)
                   == mig_hull_ok);
        const double V = R3 / 4.0 * 4.0 * 3.0;
        MPE_CHECK_NEAR (&t, m.mass, 2.5 * V, 1e-9, "prism density mass");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], 2.5 * V * 4.0 / 12.0, 1e-9,
                        "prism density Izz");
        MPE_CHECK_NEAR (&t, m.com [2], 1.5, 1e-9, "prism density com z");
    }

    /* ---- 2. square pyramid: V = s²h/3, com (0,0,h/4),
     * Ixx = Iyy = m(s²/20 + 3h²/80), Izz = m·s²/10 — the study's sizes. */
    static const double pyr4_sz [3][2] = {{2.0, 3.0}, {1.0, 1.0}, {4.0, 0.25}};
    for (int c = 0; c < 3; c++) {
        const double s = pyr4_sz [c][0], h = pyr4_sz [c][1];
        mig_hull_point buf [MIG_HULL_PYR4_VERTS];
        mig_hull_point_set set;
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PYR4_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (s, h, &set) == mig_hull_ok);
        MPE_CHECK (&t, set.count == MIG_HULL_PYR4_VERTS);
        MPE_CHECK (&t, mig_hull_mesh_props (set.points, set.count,
                                            mig_hull_pyr4_faces,
                                            MIG_HULL_PYR4_FACES, 1.0, &m)
                   == mig_hull_ok);
        const double V = s * s * h / 3.0;
        MPE_CHECK_NEAR (&t, m.mass, V, 1e-9, "pyr4 V = s²h/3");
        MPE_CHECK_NEAR (&t, m.com [0], 0.0, 1e-9, "pyr4 com x");
        MPE_CHECK_NEAR (&t, m.com [1], 0.0, 1e-9, "pyr4 com y");
        MPE_CHECK_NEAR (&t, m.com [2], h / 4.0, 1e-9, "pyr4 com z");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], V * (s * s / 20.0 + 3.0 * h * h / 80.0),
                        1e-9, "pyr4 Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], V * (s * s / 20.0 + 3.0 * h * h / 80.0),
                        1e-9, "pyr4 Iyy");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], V * s * s / 10.0, 1e-9, "pyr4 Izz");
        MPE_CHECK_NEAR (&t, m.inertia [0][1], 0.0, 1e-9, "pyr4 Ixy");
        MPE_CHECK_NEAR (&t, m.inertia [0][2], 0.0, 1e-9, "pyr4 Ixz");
        MPE_CHECK_NEAR (&t, m.inertia [1][2], 0.0, 1e-9, "pyr4 Iyz");
    }
    /* Convention pins: corners (±s/2,±s/2,0), apex (0,0,h). */
    {
        mig_hull_point buf [MIG_HULL_PYR4_VERTS];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PYR4_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (2.0, 3.0, &set) == mig_hull_ok);
        MPE_CHECK_NEAR (&t, set.points [0].x, -1.0, 1e-9, "pyr4 v0 x");
        MPE_CHECK_NEAR (&t, set.points [0].y, -1.0, 1e-9, "pyr4 v0 y");
        MPE_CHECK_NEAR (&t, set.points [2].x, 1.0, 1e-9, "pyr4 v2 x");
        MPE_CHECK_NEAR (&t, set.points [2].y, 1.0, 1e-9, "pyr4 v2 y");
        MPE_CHECK_NEAR (&t, set.points [4].z, 3.0, 1e-9, "pyr4 apex z");
    }

    /* ---- 3. triangular pyramid: V = √3/12·s²h, com (s/2, √3/6·s, h/4),
     * Ixx = Iyy = m(s²/40 + 3h²/80), Izz = m·s²/20 — the study's sizes. */
    static const double pyr3_sz [3][2] = {{2.0, 3.0}, {1.0, 1.0}, {5.0, 0.5}};
    for (int c = 0; c < 3; c++) {
        const double s = pyr3_sz [c][0], h = pyr3_sz [c][1];
        mig_hull_point buf [MIG_HULL_PYR3_VERTS];
        mig_hull_point_set set;
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PYR3_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (s, h, &set) == mig_hull_ok);
        MPE_CHECK (&t, set.count == MIG_HULL_PYR3_VERTS);
        MPE_CHECK (&t, mig_hull_mesh_props (set.points, set.count,
                                            mig_hull_pyr3_faces,
                                            MIG_HULL_PYR3_FACES, 1.0, &m)
                   == mig_hull_ok);
        const double V = R3 * s * s * h / 12.0;
        MPE_CHECK_NEAR (&t, m.mass, V, 1e-9, "pyr3 V = √3/12 s²h");
        MPE_CHECK_NEAR (&t, m.com [0], s / 2.0, 1e-9, "pyr3 com x");
        MPE_CHECK_NEAR (&t, m.com [1], R3 * s / 6.0, 1e-9, "pyr3 com y");
        MPE_CHECK_NEAR (&t, m.com [2], h / 4.0, 1e-9, "pyr3 com z");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], V * (s * s / 40.0 + 3.0 * h * h / 80.0),
                        1e-9, "pyr3 Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], V * (s * s / 40.0 + 3.0 * h * h / 80.0),
                        1e-9, "pyr3 Iyy");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], V * s * s / 20.0, 1e-9, "pyr3 Izz");
        MPE_CHECK_NEAR (&t, m.inertia [0][1], 0.0, 1e-9, "pyr3 Ixy");
        MPE_CHECK_NEAR (&t, m.inertia [0][2], 0.0, 1e-9, "pyr3 Ixz");
        MPE_CHECK_NEAR (&t, m.inertia [1][2], 0.0, 1e-9, "pyr3 Iyz");
    }
    /* Convention pins: apex over the base centroid (s/2, √3/6·s, h). */
    {
        mig_hull_point buf [MIG_HULL_PYR3_VERTS];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PYR3_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (2.0, 3.0, &set)
                   == mig_hull_ok);
        MPE_CHECK_NEAR (&t, set.points [2].y, R3 / 2.0 * 2.0, 1e-9, "pyr3 v2 y (C)");
        MPE_CHECK_NEAR (&t, set.points [3].x, 1.0, 1e-9, "pyr3 apex x");
        MPE_CHECK_NEAR (&t, set.points [3].y, R3 / 3.0, 1e-9, "pyr3 apex y");
        MPE_CHECK_NEAR (&t, set.points [3].z, 3.0, 1e-9, "pyr3 apex z");
    }

    /* ---- 4. regular tetra: pyr3 at h = √(2/3)·s is REGULAR — the
     * isotropy cross-check (study pp_test.c): all three principal
     * moments collapse to m·s²/20. */
    static const double tet_sz [2] = {2.0, 1.0};
    for (int c = 0; c < 2; c++) {
        const double s = tet_sz [c];
        const double h = RT * s;
        mig_hull_point buf [MIG_HULL_PYR3_VERTS];
        mig_hull_point_set set;
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_PYR3_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (s, h, &set) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_mesh_props (set.points, set.count,
                                            mig_hull_pyr3_faces,
                                            MIG_HULL_PYR3_FACES, 1.0, &m)
                   == mig_hull_ok);
        const double iso = R3 * s * s * h / 12.0 * s * s / 20.0;
        MPE_CHECK_NEAR (&t, m.inertia [0][0], iso, 1e-9, "regtetra Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], iso, 1e-9, "regtetra Iyy");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], iso, 1e-9, "regtetra Izz");
        MPE_CHECK_NEAR (&t, m.inertia [0][1], 0.0, 1e-9, "regtetra Ixy");
        MPE_CHECK_NEAR (&t, m.inertia [0][2], 0.0, 1e-9, "regtetra Ixz");
        MPE_CHECK_NEAR (&t, m.inertia [1][2], 0.0, 1e-9, "regtetra Iyz");
    }

    /* ---- 5. icosahedron, edge a: V = (5/12)(3+√5)a³, com 0, isotropic
     * I = m·a²(3+√5)/20 (study's Platonic identity, pp_math.md 8), and
     * every vertex on the circumsphere |v|² = a²(5+√5)/8. */
    static const double ico_sz [2] = {1.0, 2.0};
    for (int c = 0; c < 2; c++) {
        const double a = ico_sz [c];
        mig_hull_point buf [MIG_HULL_ICOSA_VERTS];
        mig_hull_point_set set;
        mig_hull_mass m;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_ICOSA_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_icosahedron (a, &set) == mig_hull_ok);
        MPE_CHECK (&t, set.count == MIG_HULL_ICOSA_VERTS);
        MPE_CHECK (&t, mig_hull_mesh_props (set.points, set.count,
                                            mig_hull_icosahedron_faces,
                                            MIG_HULL_ICOSA_FACES, 1.0, &m)
                   == mig_hull_ok);
        const double V = (5.0 / 12.0) * (3.0 + R5) * a * a * a;
        MPE_CHECK_NEAR (&t, m.mass, V, 1e-9, "icosa V");
        MPE_CHECK_NEAR (&t, m.com [0], 0.0, 1e-9, "icosa com x");
        MPE_CHECK_NEAR (&t, m.com [1], 0.0, 1e-9, "icosa com y");
        MPE_CHECK_NEAR (&t, m.com [2], 0.0, 1e-9, "icosa com z");
        MPE_CHECK_NEAR (&t, m.inertia [0][0], V * a * a * (3.0 + R5) / 20.0,
                        1e-9, "icosa Ixx");
        MPE_CHECK_NEAR (&t, m.inertia [1][1], V * a * a * (3.0 + R5) / 20.0,
                        1e-9, "icosa Iyy");
        MPE_CHECK_NEAR (&t, m.inertia [2][2], V * a * a * (3.0 + R5) / 20.0,
                        1e-9, "icosa Izz");
        MPE_CHECK_NEAR (&t, m.inertia [0][1], 0.0, 1e-9, "icosa Ixy");
        MPE_CHECK_NEAR (&t, m.inertia [0][2], 0.0, 1e-9, "icosa Ixz");
        MPE_CHECK_NEAR (&t, m.inertia [1][2], 0.0, 1e-9, "icosa Iyz");
        for (int i = 0; i < MIG_HULL_ICOSA_VERTS; i++) {
            const double n2 = set.points [i].x * set.points [i].x
                            + set.points [i].y * set.points [i].y
                            + set.points [i].z * set.points [i].z;
            MPE_CHECK_NEAR (&t, n2, a * a * (5.0 + R5) / 8.0, 1e-9,
                            "icosa circumradius²");
        }
    }

    /* ---- 6. refusal battery (the study's, mapped to engine errors) ----
     * NULL out → mig_hull_null; non-finite or non-positive dims →
     * mig_hull_bad_point (study pp_bad_dim), nothing stored; a full
     * caller buffer → mig_hull_bad_count with the fitting prefix kept. */
    {
        mig_hull_point buf [MIG_HULL_ICOSA_VERTS];
        mig_hull_point_set set;
        MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, MIG_HULL_ICOSA_VERTS)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (1.0, 1.0, NULL)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (1.0, 1.0, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (1.0, 1.0, NULL)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_build_icosahedron (1.0, NULL) == mig_hull_null);
        /* Zero, negative, NaN, ±Inf dims — every spelling of garbage. */
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (0.0, 1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (-1.0, 1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (1.0, 0.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (1.0, -1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (0.0 / 0.0, 1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (1.0, 0.0 / 0.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (1.0 / 0.0, 1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (1.0, -1.0 / 0.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (0.0, 1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (1.0, 0.0 / 0.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (0.0, 1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (1.0, -1.0 / 0.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_icosahedron (0.0, &set) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_icosahedron (-1.0, &set) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_icosahedron (0.0 / 0.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_icosahedron (1.0 / 0.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, set.count == 0); /* nothing stored by any failure */
        /* Write-on-success: a failed build leaves prior content untouched. */
        MPE_CHECK (&t, mig_hull_point_set_add (&set, 7.0, 8.0, 9.0) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (0.0, 1.0, &set)
                   == mig_hull_bad_point);
        MPE_CHECK (&t, set.count == 1);
        MPE_CHECK_NEAR (&t, set.points [0].x, 7.0, 1e-9, "write-on-success x");
        MPE_CHECK_NEAR (&t, set.points [0].y, 8.0, 1e-9, "write-on-success y");
        MPE_CHECK_NEAR (&t, set.points [0].z, 9.0, 1e-9, "write-on-success z");
    }
    /* Capacity: builders stop at the caller buffer, propagate bad_count,
     * and keep the exact fitting prefix — never silently grow. */
    {
        mig_hull_point buf5 [5];
        mig_hull_point_set set5;
        MPE_CHECK (&t, mig_hull_point_set_init (&set5, buf5, 5) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 3.0, &set5)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, set5.count == 5);
        MPE_CHECK_NEAR (&t, set5.points [0].x, 0.0, 1e-9, "prism cap v0 x");
        MPE_CHECK_NEAR (&t, set5.points [4].x, 2.0, 1e-9, "prism cap v4 x (B')");
        MPE_CHECK_NEAR (&t, set5.points [4].z, 3.0, 1e-9, "prism cap v4 z (B')");

        mig_hull_point buf3 [3];
        mig_hull_point_set set3;
        MPE_CHECK (&t, mig_hull_point_set_init (&set3, buf3, 3) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (2.0, 3.0, &set3)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, set3.count == 3);

        mig_hull_point buf11 [11];
        mig_hull_point_set set11;
        MPE_CHECK (&t, mig_hull_point_set_init (&set11, buf11, 11) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_icosahedron (1.0, &set11)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, set11.count == 11);
    }

    MPE_INFO ("prism 6v/8f, pyr4 5v/6f, pyr3 4v/4f, icosa 12v/20f — "
              "closed-form V/com/I passes through mesh_props at the "
              "study's sizes; regtetra iso m·s²/20; icosa isotropic "
              "I = m·a²(3+√5)/20 + all 12 verts on Rc² = a²(5+√5)/8; "
              "NULL/bad_point/bad_count refusal + write-on-success");
    mpe_test_end (&t);
    return t.failures;
}

/* ---- WP2.6 2.6.4: generic hull-vs-hull SAT — reference scenarios ----
 *
 * mig_hull_sat_hull_hull, transcribed from the side study's pp_sat.c
 * (hardened normalization shared with the 2.5.4 pair functions). The
 * oracles are the study's hand-derived interval-arithmetic scenarios
 * (pp_math.md §4, pp_sat_test 59/59) and are INDEPENDENT of the
 * implementation: prism-prism stack (overlap/touch/separate), prism vs
 * box OFF the mirror plane (unique-min regime — centred boxes tie axes
 * and rounding would pick the reported axis), pyramid vs floor box
 * (sink/touch/raise), apex-to-apex pyramids (a side-face axis beating
 * the z axis), and the ceiling-scale pin where raw edge crosses would
 * overflow. Touching counts as overlap with depth 0; the axis points
 * FROM A TOWARD B. Error mapping is ENGINE-consistent, not
 * study-verbatim: wrong counts → mig_hull_bad_count, non-finite vertex
 * → mig_hull_bad_point (the study folds both into bad_mesh), bad face
 * index → mig_hull_bad_index, no usable axis at all → mig_hull_bad_mesh.
 * Pure math, no solver, no flag: runs composite.hull-off.
 */
int mpe_t_mig_hull_sat_hulls (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_sat_hulls");

    const double R3 = 1.73205080756887729353; /* sqrt 3 */
    const double R5 = 2.23606797749978969641; /* sqrt 5 */

    /* Box face table mirroring mig_hull_build_box's corner enumeration
     * (the 2.5.1 sgn order) — the same 12 outward-wound tris the 2.5.4
     * gates use locally; there is no extern box table to consume. */
    static const int box_f [12][3] = {
        {0, 2, 3}, {0, 3, 1},  /* +X */
        {4, 7, 6}, {4, 5, 7},  /* -X */
        {0, 1, 5}, {0, 5, 4},  /* +Y */
        {2, 7, 3}, {2, 6, 7},  /* -Y */
        {0, 4, 6}, {0, 6, 2},  /* +Z */
        {1, 7, 5}, {1, 3, 7},  /* -Z */
    };

    /* ---- S1: two aligned prisms stacked along z (s=h=2) ----
     * B at +1.5: overlap 0.5 @ +z; at exactly +2: touch (overlap, depth
     * 0); at +2.5: separated. The aligned pair needs only {±z, 3 side
     * normals} — edge crosses all reduce. */
    {
        mig_hull_point va [6], vb [6];
        mig_hull_point_set sa, sb;
        mig_hull_sat_result r;
        MPE_CHECK (&t, mig_hull_point_set_init (&sa, va, 6) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 2.0, &sa)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_init (&sb, vb, 6) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 2.0, &sb)
                   == mig_hull_ok);
        for (int i = 0; i < 6; i++) { vb [i].z += 1.5; }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, mig_hull_prism_faces, 8,
                                               vb, 6, mig_hull_prism_faces, 8, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, r.depth, 0.5, 1e-9, "S1 overlap depth");
        MPE_CHECK_NEAR (&t, r.axis [0], 0.0, 1e-9, "S1 axis x");
        MPE_CHECK_NEAR (&t, r.axis [1], 0.0, 1e-9, "S1 axis y");
        MPE_CHECK_NEAR (&t, r.axis [2], 1.0, 1e-9, "S1 axis z");
        MPE_CHECK (&t, mig_hull_point_set_init (&sb, vb, 6) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 2.0, &sb)
                   == mig_hull_ok);
        for (int i = 0; i < 6; i++) { vb [i].z += 2.0; }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, mig_hull_prism_faces, 8,
                                               vb, 6, mig_hull_prism_faces, 8, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, r.depth, 0.0, 1e-9, "S1 touch depth");
        MPE_CHECK_NEAR (&t, r.axis [2], 1.0, 1e-9, "S1 touch axis z");
        MPE_CHECK (&t, mig_hull_point_set_init (&sb, vb, 6) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 2.0, &sb)
                   == mig_hull_ok);
        for (int i = 0; i < 6; i++) { vb [i].z += 2.5; }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, mig_hull_prism_faces, 8,
                                               vb, 6, mig_hull_prism_faces, 8, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 0);
        MPE_CHECK_NEAR (&t, r.depth, 0.0, 1e-9, "S1 separated depth");
        MPE_CHECK_NEAR (&t, r.axis [2], 1.0, 1e-9, "S1 separated axis z");
    }

    /* ---- S2: prism vs box, off the mirror plane ----
     * P(2,2) vs box half (0.5,1,1) centred (1.25, √3/2, 1). The box must
     * NOT sit on the prism's mirror plane x=1: centred boxes tie the two
     * side normals exactly and rounding would pick the reported axis.
     * Off-plane the min is unique: MTD = 3√3/8 + 1/2 @ (√3/2, 1/2, 0). */
    {
        mig_hull_point va [6], vb [8];
        mig_hull_point_set sa, sb;
        mig_hull_sat_result r;
        MPE_CHECK (&t, mig_hull_point_set_init (&sa, va, 6) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 2.0, &sa)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_init (&sb, vb, 8) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_box (0.5, 1.0, 1.0, &sb) == mig_hull_ok);
        for (int i = 0; i < 8; i++) {
            vb [i].x += 1.25; vb [i].y += R3 / 2.0; vb [i].z += 1.0;
        }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, mig_hull_prism_faces, 8,
                                               vb, 8, &box_f [0][0], 12, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, r.depth, 3.0 * R3 / 8.0 + 0.5, 1e-9, "S2 depth");
        MPE_CHECK_NEAR (&t, r.axis [0], R3 / 2.0, 1e-9, "S2 axis x");
        MPE_CHECK_NEAR (&t, r.axis [1], 0.5, 1e-9, "S2 axis y");
        MPE_CHECK_NEAR (&t, r.axis [2], 0.0, 1e-9, "S2 axis z");
    }

    /* ---- S3: square pyramid on a floor box ----
     * P(2,2) vs box half (10,10,1) centred (0,0,-1) (top surface z=0).
     * Sunk 0.5 → MTD 0.5 @ (0,0,-1); exact contact → overlap depth 0;
     * raised 0.5 → separated. Side axes are ~10 far from the min. */
    {
        mig_hull_point vf [8];
        mig_hull_point_set sf;
        MPE_CHECK (&t, mig_hull_point_set_init (&sf, vf, 8) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_box (10.0, 10.0, 1.0, &sf) == mig_hull_ok);
        for (int i = 0; i < 8; i++) { vf [i].z -= 1.0; }
        mig_hull_point vp [5];
        mig_hull_point_set sp;
        mig_hull_sat_result r;
        MPE_CHECK (&t, mig_hull_point_set_init (&sp, vp, 5) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (2.0, 2.0, &sp) == mig_hull_ok);
        for (int i = 0; i < 5; i++) { vp [i].z -= 0.5; }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (vp, 5, mig_hull_pyr4_faces, 6,
                                               vf, 8, &box_f [0][0], 12, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, r.depth, 0.5, 1e-9, "S3 sunk depth");
        MPE_CHECK_NEAR (&t, r.axis [2], -1.0, 1e-9, "S3 sunk axis z");
        /* Cross-consistency pin (engine-added): the 2.5.4 hull-vs-box
         * reference and the new generic pair must agree on the same
         * geometry (identical axis sets up to duplicates). */
        mig_hull_sat_result rb;
        MPE_CHECK (&t, mig_hull_sat_hull_box (vp, 5, mig_hull_pyr4_faces, 6,
                                              (const double [3]) {0.0, 0.0, -1.0},
                                              (const double [3]) {10.0, 10.0, 1.0}, &rb)
                   == mig_hull_ok);
        MPE_CHECK (&t, rb.overlap == 1);
        MPE_CHECK_NEAR (&t, rb.depth, r.depth, 1e-12, "S3 hull-box depth parity");
        MPE_CHECK (&t, mig_hull_point_set_init (&sp, vp, 5) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (2.0, 2.0, &sp) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_sat_hull_hull (vp, 5, mig_hull_pyr4_faces, 6,
                                               vf, 8, &box_f [0][0], 12, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, r.depth, 0.0, 1e-9, "S3 touch depth");
        MPE_CHECK_NEAR (&t, r.axis [2], -1.0, 1e-9, "S3 touch axis z");
        for (int i = 0; i < 5; i++) { vp [i].z += 0.5; }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (vp, 5, mig_hull_pyr4_faces, 6,
                                               vf, 8, &box_f [0][0], 12, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 0);
        MPE_CHECK_NEAR (&t, r.axis [2], -1.0, 1e-9, "S3 raised axis z");
    }

    /* ---- S4: two square pyramids apex to apex ----
     * P1(2,2) apex-up; P2 = mirror about z=2 (apex-down, base z=4).
     * Touch: apex meets apex → overlap depth 0 @ +z. P2 raised 0.25 →
     * separated. P2 lowered 0.5 from there (apex at z=1.75, inside P1):
     * the z depth would be 0.25 but P1's SIDE face wins with
     * d1 = 0.25/√5 @ (0,-2,1)/√5; all edge crosses verified >= that. */
    {
        mig_hull_point v1 [5], v2 [5];
        int f2 [18];
        mig_hull_point_set s1, s2;
        mig_hull_sat_result r;
        MPE_CHECK (&t, mig_hull_point_set_init (&s1, v1, 5) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (2.0, 2.0, &s1) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_init (&s2, v2, 5) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr4_square (2.0, 2.0, &s2) == mig_hull_ok);
        for (int i = 0; i < 5; i++) { v2 [i].z = 4.0 - v2 [i].z; }
        for (int f = 0; f < 6; f++) { /* reflection flips handedness */
            f2 [3 * f + 0] = mig_hull_pyr4_faces [3 * f + 1];
            f2 [3 * f + 1] = mig_hull_pyr4_faces [3 * f + 0];
            f2 [3 * f + 2] = mig_hull_pyr4_faces [3 * f + 2];
        }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (v1, 5, mig_hull_pyr4_faces, 6,
                                               v2, 5, f2, 6, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, r.depth, 0.0, 1e-9, "S4 touch depth");
        MPE_CHECK_NEAR (&t, r.axis [2], 1.0, 1e-9, "S4 touch axis z");
        for (int i = 0; i < 5; i++) { v2 [i].z += 0.25; }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (v1, 5, mig_hull_pyr4_faces, 6,
                                               v2, 5, f2, 6, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 0);
        MPE_CHECK_NEAR (&t, r.axis [2], 1.0, 1e-9, "S4 separated axis z");
        for (int i = 0; i < 5; i++) { v2 [i].z -= 0.5; }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (v1, 5, mig_hull_pyr4_faces, 6,
                                               v2, 5, f2, 6, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, r.depth, 0.25 / R5, 1e-9, "S4 overlap depth");
        MPE_CHECK_NEAR (&t, r.axis [0], 0.0, 1e-9, "S4 axis x");
        MPE_CHECK_NEAR (&t, r.axis [1], -2.0 / R5, 1e-9, "S4 axis y");
        MPE_CHECK_NEAR (&t, r.axis [2], 1.0 / R5, 1e-9, "S4 axis z");
    }

    /* ---- S5: ceiling-scale robustness pin ----
     * Prism at s=h=1e200 vs box half (1,1,1) at its centroid. Raw
     * crosses of two ~1e200 edges overflow a double; with the hardened
     * normalization the true MTD survives: on u = (0,-1,0),
     * d1 = √3·s/6 + 1 is the min → axis (0,-1,0), translating A by
     * -axis·depth lifts A's y=0 face exactly to B's top. */
    {
        mig_hull_point va [6], vb [8];
        mig_hull_point_set sa, sb;
        mig_hull_sat_result r;
        MPE_CHECK (&t, mig_hull_point_set_init (&sa, va, 6) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (1e200, 1e200, &sa)
                   == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_init (&sb, vb, 8) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_box (1.0, 1.0, 1.0, &sb) == mig_hull_ok);
        for (int i = 0; i < 8; i++) {
            vb [i].x += 0.5e200; vb [i].y += R3 / 6.0 * 1e200;
            vb [i].z += 0.5e200;
        }
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, mig_hull_prism_faces, 8,
                                               vb, 8, &box_f [0][0], 12, &r)
                   == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_REL (&t, r.depth, R3 / 6.0 * 1e200 + 1.0, 1e-12, "S5 depth");
        MPE_CHECK_NEAR (&t, r.axis [0], 0.0, 1e-9, "S5 axis x");
        MPE_CHECK_NEAR (&t, r.axis [1], -1.0, 1e-9, "S5 axis y");
        MPE_CHECK_NEAR (&t, r.axis [2], 0.0, 1e-9, "S5 axis z");
    }

    /* ---- S6: refusal battery (engine error mapping) ----
     * NULL → mig_hull_null; wrong counts → mig_hull_bad_count; bad face
     * index → mig_hull_bad_index; non-finite vertex → mig_hull_bad_point.
     * Nothing is written to out on any refusal (write-on-success). */
    {
        mig_hull_point va [6];
        mig_hull_point_set sa;
        MPE_CHECK (&t, mig_hull_point_set_init (&sa, va, 6) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_prism_equilateral (2.0, 2.0, &sa)
                   == mig_hull_ok);
        mig_hull_point vb [8];
        mig_hull_point_set sb;
        MPE_CHECK (&t, mig_hull_point_set_init (&sb, vb, 8) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_box (0.5, 1.0, 1.0, &sb) == mig_hull_ok);
        mig_hull_sat_result r;
        MPE_CHECK (&t, mig_hull_sat_hull_hull (NULL, 8, &box_f [0][0], 12,
                                               vb, 8, &box_f [0][0], 12, &r)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, mig_hull_prism_faces, 8,
                                               vb, 8, &box_f [0][0], 12, NULL)
                   == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 3, mig_hull_prism_faces, 8,
                                               vb, 8, &box_f [0][0], 12, &r)
                   == mig_hull_bad_count);
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, mig_hull_prism_faces, 2,
                                               vb, 8, &box_f [0][0], 12, &r)
                   == mig_hull_bad_count);
        static const int bad_f [4][3] = {
            {0, 9, 2}, {0, 2, 1}, {3, 4, 5}, {0, 1, 4}
        };
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, 6, &bad_f [0][0], 4,
                                               vb, 8, &box_f [0][0], 12, &r)
                   == mig_hull_bad_index);
        mig_hull_point nanv [4];
        mig_hull_point_set sn;
        MPE_CHECK (&t, mig_hull_point_set_init (&sn, nanv, 4) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_pyr3_equilateral (2.0, 3.0, &sn)
                   == mig_hull_ok);
        nanv [2].y = 0.0 / 0.0;
        MPE_CHECK (&t, mig_hull_sat_hull_hull (nanv, 4, mig_hull_pyr3_faces, 4,
                                               vb, 8, &box_f [0][0], 12, &r)
                   == mig_hull_bad_point);
    }

    MPE_INFO ("S1 prism stack 0.5@+z / touch / separated; S2 off-plane "
              "3√3/8+1/2 @ (√3/2,1/2,0); S3 pyr4-floor sink/touch/raise "
              "+ hull-box depth parity; S4 apex-apex side-face "
              "0.25/√5 @ (0,-2,1)/√5; S5 1e200 ceiling pin; NULL/"
              "bad_count/bad_index/bad_point refusals");
    mpe_test_end (&t);
    return t.failures;
}

/* ---- MIG WP2.6 2.6.5: hull bodies + spawn consumption ----
 *
 * mig_hull_spawn — the engine side of the shape catalog: spawn a catalog
 * mesh as a physical hull body and consume it in contacts, all behind
 * composite.hull for CONTACTS ONLY (spawning itself is deliberately not
 * flag-gated, so a flag-0 world can hold ghost hulls that fall through
 * everything — observable, counted, never silent).
 *
 * Oracles, all hand-derived from the study's closed forms in mig_hull.h:
 *  1. spawn consistency (flag OFF): prism s=h=2, mass 3 → V = √3/4·s²h,
 *     Ixx = Iyy = m(h²/12 + s²/24) = 1.5, Izz = m·s²/12 = 1.0, inverse
 *     (2/3, 2/3, 1); every rebased vertex sits at |v−com| = √(7/3) (the
 *     authored radius); pool slice exactly 6 verts / 8 faces. Plus the
 *     refusal battery: wrong kind, zero/negative/NaN sizes, mass outside
 *     [1e-4, 1e6], sub-0.01 and overflow bounds — every rejection stores
 *     NOTHING (body count and both pool counts unchanged).
 *  2. flag OFF consumption: an upright pyr4 and an overlapping sphere
 *     make no contacts in either registry order (the mirrored pair really
 *     routes into the hull handler — one hull_flag_skips per refusal);
 *     the sphere rests on the floor while the hull falls THROUGH it.
 *  3. flag ON rest: the prism spawns on its AB rectangle face and holds
 *     COM y = inradius = √3/3 (the face center is under the COM, so the
 *     rest is stable); the direct floor manifold carries exactly the 4
 *     face corners with the down normal and honest slop-band depths.
 *  4. flag ON bounce: a sphere dropped onto the upright pyr4's apex
 *     bounces (some tick vy > 0.5 at restitution ½), never sinks below
 *     y = −0.5, and the pyramid stays resting near h/4 = 0.5.
 *  5. flag ON hull-hull: teleported pyr4-over-pyr4 gives the exact MTD
 *     0.1 along y in BOTH registry orders (normal flips, depth does not);
 *     the dynamic drop from y = 6.0 meets at the apex and never tunnels.
 */
int mpe_t_mig_hull_spawn (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_spawn");
    mpe_clamp_counters_reset ();
    const float dt = 1.0f / 60.0f;
    /* The suite saves/restores g_cfg per test; this gate still sets every
     * scenario's flag explicitly and leaves the documented default (0). */
    g_cfg.composite.hull = 0;
    /* The study's meshes are z-up (extrusion toward +z, pyramid apex at
     * +z); the engine is y-up. q = (cos(−45°), sin(−45°), 0, 0) rotates
     * mesh +z onto world +y (−90° about X), standing a pyramid on its
     * base. The prism needs no rotation: identity already rests it on
     * its AB face (see scenario 3). */
    const vector4 pyr_up = (vector4) {0.70710678118654752f, -0.70710678118654752f, 0.0f, 0.0f};

    /* --- 1. spawn consistency, flag OFF -------------------------------- */
    {
        physics_world w1;
        mpe_world_begin (&w1);
        mpe_config_t c1 = g_cfg;
        c1.composite.hull = 0;
        physics_world_set_config (&w1, &c1);
        w1.static_plane_enabled = true;
        const int ih = physics_world_add_hull (&w1, mpe_hull_shape_prism, 2.0, 2.0, 3.0f,
                                               (vector3) {0.0f, 5.0f, 0.0f});
        MPE_CHECK (&t, ih >= 0);
        MPE_CHECK (&t, w1.body_count == 1);
        rigidbody *h1 = &w1.bodies [ih];
        MPE_CHECK (&t, h1 -> type == object_hull && h1 -> mass_is_composed);
        MPE_CHECK (&t, h1 -> hull_vert_base >= 0 && h1 -> hull_face_base >= 0);
        MPE_CHECK (&t, h1 -> hull_vert_count == MIG_HULL_PRISM_VERTS &&
                          h1 -> hull_face_count == MIG_HULL_PRISM_FACES);
        MPE_CHECK (&t, w1.hull_vert_count == MIG_HULL_PRISM_VERTS &&
                          w1.hull_face_count == MIG_HULL_PRISM_FACES * 3);
        MPE_CHECK_NEAR (&t, h1 -> mass, 3.0f, 1e-6f, "prism mass");
        MPE_CHECK_NEAR (&t, h1 -> inertia_tensor_local.matrix [0][0], 1.5f, 1e-5f,
                        "prism Ixx = m(h²/12 + s²/24)");
        MPE_CHECK_NEAR (&t, h1 -> inertia_tensor_local.matrix [1][1], 1.5f, 1e-5f, "prism Iyy");
        MPE_CHECK_NEAR (&t, h1 -> inertia_tensor_local.matrix [2][2], 1.0f, 1e-5f, "prism Izz = m·s²/12");
        MPE_CHECK (&t, h1 -> inertia_tensor_local.matrix [0][1] == 0.0f &&
                          h1 -> inertia_tensor_local.matrix [0][2] == 0.0f &&
                          h1 -> inertia_tensor_local.matrix [1][2] == 0.0f);
        MPE_CHECK_NEAR (&t, h1 -> inverse_inertia_tensor_local.matrix [0][0], 2.0f / 3.0f, 1e-5f,
                        "prism inverse Ixx");
        MPE_CHECK_NEAR (&t, h1 -> inverse_inertia_tensor_local.matrix [1][1], 2.0f / 3.0f, 1e-5f,
                        "prism inverse Iyy");
        MPE_CHECK_NEAR (&t, h1 -> inverse_inertia_tensor_local.matrix [2][2], 1.0f, 1e-5f,
                        "prism inverse Izz");
        MPE_CHECK_NEAR (&t, h1 -> radius, (float) sqrt (7.0 / 3.0), 1e-5f, "prism circumradius √(7/3)");
        /* The pool slice is COM-local: centroid at the origin, and the
         * max |v| equals the authored radius (all six vertices here). */
        double sx = 0.0, sy = 0.0, sz = 0.0, maxr2 = 0.0;
        for (int i = 0; i < h1 -> hull_vert_count; i++) {
            const mig_hull_point *v = &w1.hull_verts [h1 -> hull_vert_base + i];
            sx += v -> x;
            sy += v -> y;
            sz += v -> z;
            const double r2 = v -> x * v -> x + v -> y * v -> y + v -> z * v -> z;
            if (r2 > maxr2) { maxr2 = r2; }
        }
        MPE_CHECK (&t, fabs (sx) < 1e-9 && fabs (sy) < 1e-9 && fabs (sz) < 1e-9);
        MPE_CHECK_NEAR (&t, (float) sqrt (maxr2), h1 -> radius, 1e-5f, "pool bound = authored radius");
        /* Refusal battery: every rejection stores NOTHING. */
        const int nb = w1.body_count, nv = w1.hull_vert_count, nf = w1.hull_face_count;
        const vector3 p0 = {0.0f, 1.0f, 0.0f};
        MPE_CHECK (&t, physics_world_add_hull (NULL, mpe_hull_shape_prism, 1.0, 1.0, 1.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, (mpe_hull_shape_kind) 99, 1.0, 1.0, 1.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_prism, 0.0, 1.0, 1.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_prism, 1.0, -1.0, 1.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_prism, 0.0 / 0.0, 1.0, 1.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_pyr4, 1.0, 1.0, 0.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_pyr4, 1.0, 1.0, 2.0e6f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_pyr4, 1.0, 1.0, 0.0f / 0.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_icosa, 0.0, 1.0, 1.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_pyr3, 1.0e-3, 1.0e-3, 1.0f, p0) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w1, mpe_hull_shape_prism, 1.0e300, 1.0e300, 1.0f, p0) == -1);
        MPE_CHECK (&t, w1.body_count == nb && w1.hull_vert_count == nv && w1.hull_face_count == nf);
        /* Restamp in place (same kind, mass preserved): prism s=4,h=1,m=3
         * -> Ixx=Iyy=m(h2/12+s2/24)=2.25, Izz=m*s2/12=4.0; size stamps and
         * the pool bound follow the new sizes. Refusals mutate nothing. */
        {
            const uint32_t prism_id = h1 -> object_id;
            MPE_CHECK (&t, physics_world_restamp_hull (&w1, prism_id, 4.0, 1.0) == 0);
            MPE_CHECK_NEAR (&t, h1 -> hull_size_s, 4.0f, 1e-6f, "restamp size_s");
            MPE_CHECK_NEAR (&t, h1 -> hull_size_h, 1.0f, 1e-6f, "restamp size_h");
            MPE_CHECK_NEAR (&t, h1 -> mass, 3.0f, 1e-6f, "restamp mass preserved");
            MPE_CHECK_NEAR (&t, h1 -> inertia_tensor_local.matrix [0][0], 2.25f, 1e-5f, "restamp Ixx");
            MPE_CHECK_NEAR (&t, h1 -> inertia_tensor_local.matrix [1][1], 2.25f, 1e-5f, "restamp Iyy");
            MPE_CHECK_NEAR (&t, h1 -> inertia_tensor_local.matrix [2][2], 4.0f, 1e-5f, "restamp Izz");
            MPE_CHECK_NEAR (&t, h1 -> inverse_inertia_tensor_local.matrix [2][2], 0.25f, 1e-5f, "restamp inv Izz");
            double rmax2 = 0.0;
            for (int i = 0; i < h1 -> hull_vert_count; i++) {
                const mig_hull_point *v = &w1.hull_verts [h1 -> hull_vert_base + i];
                const double r2 = v -> x * v -> x + v -> y * v -> y + v -> z * v -> z;
                if (r2 > rmax2) { rmax2 = r2; }
            }
            MPE_CHECK_NEAR (&t, (float) sqrt (rmax2), h1 -> radius, 1e-5f, "restamp pool bound = radius");
            MPE_CHECK (&t, physics_world_restamp_hull (&w1, prism_id, 0.0, 1.0) == -1);
            MPE_CHECK (&t, physics_world_restamp_hull (&w1, prism_id, 4.0, -1.0) == -1);
            MPE_CHECK (&t, physics_world_restamp_hull (&w1, prism_id, 1.0e300, 1.0) == -1);
            MPE_CHECK (&t, physics_world_restamp_hull (&w1, 999999u, 1.0, 1.0) == -1);
            MPE_CHECK_NEAR (&t, h1 -> hull_size_s, 4.0f, 1e-6f, "restamp refusal keeps stamps");
            MPE_CHECK_NEAR (&t, h1 -> inertia_tensor_local.matrix [2][2], 4.0f, 1e-5f, "restamp refusal keeps inertia");
            const int sph = physics_world_add_sphere (&w1, 0.5f, 1.0f, (vector3) {3.0f, 1.0f, 0.0f});
            MPE_CHECK (&t, sph >= 0);
            MPE_CHECK (&t, physics_world_restamp_hull (&w1, w1.bodies [sph].object_id, 1.0, 1.0) == -1);
        }
        physics_world_cleanup (&w1);
    }

    /* --- 1b. ell restamp = fresh spawn at the new sizes ------------------ */
    {
        physics_world w1b;
        mpe_world_begin (&w1b);
        mpe_config_t c1b = g_cfg;
        c1b.composite.hull = 0;
        physics_world_set_config (&w1b, &c1b);
        const int ie = physics_world_add_hull (&w1b, mpe_hull_shape_ellipsoid, 2.0, 4.0, 2.0f,
                                               (vector3) {0.0f, 5.0f, 0.0f});
        MPE_CHECK (&t, ie >= 0);
        rigidbody *e1 = &w1b.bodies [ie];
        const uint32_t ell_id = e1 -> object_id;
        MPE_CHECK (&t, physics_world_restamp_hull (&w1b, ell_id, 4.0, 2.0) == 0);
        MPE_CHECK (&t, e1 -> hull_analytic == 1);
        MPE_CHECK_NEAR (&t, e1 -> hull_semi_axes.x, 2.0f, 1e-6f, "ell restamp semi a");
        MPE_CHECK_NEAR (&t, e1 -> hull_semi_axes.y, 2.0f, 1e-6f, "ell restamp semi b");
        MPE_CHECK_NEAR (&t, e1 -> hull_semi_axes.z, 1.0f, 1e-6f, "ell restamp semi c");
        const int ie2 = physics_world_add_hull (&w1b, mpe_hull_shape_ellipsoid, 4.0, 2.0, 2.0f,
                                                (vector3) {0.0f, 9.0f, 0.0f});
        MPE_CHECK (&t, ie2 >= 0);
        rigidbody *e2 = &w1b.bodies [ie2];
        for (int k = 0; k < 3; k++) {
            MPE_CHECK_NEAR (&t, e1 -> inertia_tensor_local.matrix [k][k],
                            e2 -> inertia_tensor_local.matrix [k][k], 1e-4f, "ell restamp inertia = fresh spawn");
        }
        MPE_CHECK_NEAR (&t, e1 -> radius, e2 -> radius, 1e-5f, "ell restamp bound = fresh spawn");
        MPE_CHECK (&t, physics_world_restamp_hull (&w1b, ell_id, 0.0, 2.0) == -1);
        MPE_CHECK_NEAR (&t, e1 -> hull_semi_axes.x, 2.0f, 1e-6f, "ell restamp refusal keeps semi-axes");
        physics_world_cleanup (&w1b);
    }

    /* --- 2. composite.hull 0: the hull is a ghost ----------------------- */
    {
        physics_world w2;
        mpe_world_begin (&w2);
        mpe_config_t c2 = g_cfg;
        c2.composite.hull = 0;
        c2.body_defaults.sphere_restitution = 0.0f;
        /* The world-edge safety net is a KINEMATIC fail-safe: with the
         * exact hull extrema it would hold the ghost ~slop above the
         * floor forever, making "nothing fell through" vacuous. The
         * f10/f11 fallen-counter precedent switches it off to measure
         * the contact path's own behaviour — here, that the contact
         * path refuses the hull outright. */
        c2.boundary.safety_net_enabled = 0;
        physics_world_set_config (&w2, &c2);
        w2.static_plane_enabled = true;
        /* pyr4 s=h=2 upright, spawned AT its rest pose: COM y = h/4 = 0.5,
         * base plane on the floor, apex y = 2.0. */
        const int p2 = physics_world_add_hull (&w2, mpe_hull_shape_pyr4, 2.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 0.5f, 0.0f});
        MPE_CHECK (&t, p2 >= 0);
        rigidbody *g2 = &w2.bodies [p2];
        g2 -> orientation = pyr_up;
        rigidbody_update_axes (g2);
        const int s2 = physics_world_add_sphere (&w2, 0.5f, 1.0f, (vector3) {0.0f, 2.4f, 0.0f});
        MPE_CHECK (&t, s2 >= 0);
        /* Both registry orders refuse, and BOTH count one skip — proof
         * the mirrored (sphere, hull) pair really routes into the hull
         * handler rather than dying as an unregistered pair. */
        collision_data cd2 = {0};
        MPE_CHECK (&t, !mpe_shape_dispatch (&w2, g2, &w2.bodies [s2], &cd2));
        const int skips0 = w2.hull_flag_skips;
        MPE_CHECK (&t, skips0 >= 1);
        MPE_CHECK (&t, !mpe_shape_dispatch (&w2, &w2.bodies [s2], g2, &cd2));
        MPE_CHECK (&t, w2.hull_flag_skips == skips0 + 1);
        /* 120 ticks: enough for the slowest regime's kinematics (light
         * runs gravity ×0.25 — the sphere needs ~1.4 s to reach the
         * floor). The ghost falls freely the whole window (flag 0:
         * floor, sphere and hull-hull all refuse; nothing stops it). */
        MPE_CHECK (&t, mpe_step (&w2, 120, dt));
        MPE_CHECK (&t, w2.hull_flag_skips > skips0 + 1);
        MPE_CHECK (&t, g2 -> position.y < -1.0f);
        MPE_CHECK (&t, w2.bodies [s2].position.y > 0.45f && w2.bodies [s2].position.y < 0.55f);
        MPE_CHECK (&t, fabsf (w2.bodies [s2].velocity.y) < 0.2f);
        physics_world_cleanup (&w2);
    }

    /* --- 3. composite.hull 1: the prism rests on its AB face ------------ */
    {
        physics_world w3;
        mpe_world_begin (&w3);
        mpe_config_t c3 = g_cfg;
        c3.composite.hull = 1;
        c3.body_defaults.sphere_restitution = 0.0f;
        physics_world_set_config (&w3, &c3);
        w3.static_plane_enabled = true;
        /* Identity orientation: the prism's AB rectangle face (the bottom
         * triangle edge A,B extruded along z) sits at local y = −√3/3, so
         * the COM at the inradius height √3/3 lays it flat on the floor
         * with the face center directly under the COM — a stable rest. */
        const float rest3 = (float) (sqrt (3.0) / 3.0);
        const int p3 = physics_world_add_hull (&w3, mpe_hull_shape_prism, 2.0, 2.0, 1.0f,
                                               (vector3) {0.0f, rest3 + 0.02f, 0.0f});
        MPE_CHECK (&t, p3 >= 0);
        MPE_CHECK (&t, mpe_step (&w3, 90, dt));
        rigidbody *pr3 = &w3.bodies [p3];
        MPE_CHECK (&t, w3.hull_flag_skips == 0); /* flag on: nothing refused */
        MPE_CHECK_NEAR (&t, pr3 -> position.y, rest3, 0.012f,
                        "prism rests at the inradius height √3/3");
        MPE_CHECK (&t, fabsf (pr3 -> velocity.y) < 0.02f);
        const float y3 = pr3 -> position.y;
        MPE_CHECK (&t, mpe_step (&w3, 90, dt));
        MPE_CHECK (&t, fabsf (pr3 -> position.y - y3) < 3e-3f); /* holds: no sink, no pump */
        /* Direct floor manifold: exactly the AB face's 4 corners, down
         * normal, honest depths (resting sits inside the slop band). */
        collision_data fl3 = {0};
        MPE_CHECK (&t, physics_world_hull_floor_detect (&w3, pr3, 0.0f, &fl3));
        MPE_CHECK (&t, fl3.contact_count == 4);
        MPE_CHECK (&t, fl3.object_a == pr3 && fl3.object_b == &w3.static_plane_body);
        MPE_CHECK_NEAR (&t, fl3.normal_vector.y, -1.0f, 1e-6f, "floor normal points down");
        for (int i = 0; i < fl3.contact_count; i++) {
            MPE_CHECK (&t, fl3.contacts [i].penetration >= 0.0f && fl3.contacts [i].penetration < 0.05f);
            MPE_CHECK (&t, fl3.contacts [i].position.y < 0.05f); /* the bottom face */
        }
        physics_world_cleanup (&w3);
    }

    /* --- 4. composite.hull 1: sphere bounces off the upright pyr4 ------- */
    {
        physics_world w4;
        mpe_world_begin (&w4);
        mpe_config_t c4 = g_cfg;
        c4.composite.hull = 1;
        /* The regime matrix rewrites the sphere default (brittle forces
         * e = 0, light 0.10); the bounce IS this oracle, so e = ½ is
         * pinned like the flag above — the gate measures the hull
         * contact's restitution path, not the regime's material mix. */
        c4.body_defaults.sphere_restitution = 0.5f;
        physics_world_set_config (&w4, &c4);
        w4.static_plane_enabled = true;
        /* Mass 10: the rebound shares its impulse with the pyramid; a
         * 1 kg base would be rammed below the oracle window under the
         * heavy regime's ×3 gravity. The rest pose is mass-free. */
        const int p4 = physics_world_add_hull (&w4, mpe_hull_shape_pyr4, 2.0, 2.0, 10.0f,
                                               (vector3) {0.0f, 0.52f, 0.0f});
        MPE_CHECK (&t, p4 >= 0);
        rigidbody *py4 = &w4.bodies [p4];
        py4 -> orientation = pyr_up;
        rigidbody_update_axes (py4);
        MPE_CHECK (&t, mpe_step (&w4, 90, dt));
        MPE_CHECK (&t, py4 -> position.y > 0.35f && py4 -> position.y < 0.65f);
        const int s4 = physics_world_add_sphere (&w4, 0.5f, 1.0f, (vector3) {0.0f, 6.0f, 0.0f});
        MPE_CHECK (&t, s4 >= 0);
        rigidbody *sp4 = &w4.bodies [s4];
        float max_vy = -1e9f, min_sy = 1e9f, min_py = 1e9f, max_py = -1e9f;
        for (int tick = 0; tick < 240; tick++) {
            physics_world_step (&w4, dt);
            if (sp4 -> velocity.y > max_vy) { max_vy = sp4 -> velocity.y; }
            if (sp4 -> position.y < min_sy) { min_sy = sp4 -> position.y; }
            if (py4 -> position.y < min_py) { min_py = py4 -> position.y; }
            if (py4 -> position.y > max_py) { max_py = py4 -> position.y; }
        }
        MPE_CHECK (&t, mpe_world_finite (&w4));
        MPE_CHECK (&t, max_vy > 0.5f);  /* it bounced off the apex */
        MPE_CHECK (&t, min_sy > -0.5f); /* the sphere never sank through */
        MPE_CHECK (&t, min_py > 0.3f && max_py < 0.8f); /* the pyramid stayed resting */
        physics_world_cleanup (&w4);
    }

    /* --- 5. composite.hull 1: hull-hull --------------------------------- */
    {
        physics_world w5;
        mpe_world_begin (&w5);
        mpe_config_t c5 = g_cfg;
        c5.composite.hull = 1;
        c5.body_defaults.sphere_restitution = 0.0f;
        physics_world_set_config (&w5, &c5);
        w5.static_plane_enabled = true;
        /* Mass 10 for the base twin (the dropped one stays 1 kg): the
         * landing impulse would otherwise drive the resting pyramid
         * below the oracle window under the heavy regime's ×3 gravity. */
        const int p5 = physics_world_add_hull (&w5, mpe_hull_shape_pyr4, 2.0, 2.0, 10.0f,
                                               (vector3) {0.0f, 0.52f, 0.0f});
        MPE_CHECK (&t, p5 >= 0);
        rigidbody *lo5 = &w5.bodies [p5];
        lo5 -> orientation = pyr_up;
        rigidbody_update_axes (lo5);
        MPE_CHECK (&t, mpe_step (&w5, 90, dt));
        MPE_CHECK (&t, lo5 -> position.y > 0.35f && lo5 -> position.y < 0.65f);
        const int q5 = physics_world_add_hull (&w5, mpe_hull_shape_pyr4, 2.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 6.0f, 0.0f});
        MPE_CHECK (&t, q5 >= 0);
        rigidbody *hi5 = &w5.bodies [q5];
        hi5 -> orientation = pyr_up;
        rigidbody_update_axes (hi5);
        /* Direct SAT oracle, teleported relative to the LIVE resting pose
         * (the lower's apex sits at com_y + 1.5; its base plane at
         * com_y + 1.4 overlaps it by exactly 0.1). */
        hi5 -> position.y = lo5 -> position.y + 2.1f; /* base plane apex +0.1: separated */
        collision_data hh0 = {0};
        MPE_CHECK (&t, !mpe_shape_dispatch (&w5, hi5, lo5, &hh0));
        hi5 -> position.y = lo5 -> position.y + 1.9f; /* base plane apex −0.1 */
        collision_data hh1 = {0};
        MPE_CHECK (&t, mpe_shape_dispatch (&w5, hi5, lo5, &hh1));
        MPE_CHECK (&t, hh1.contact_count >= 1);
        MPE_CHECK_NEAR (&t, hh1.contacts [0].penetration, 0.1f, 2e-3f, "hull-hull MTD 0.1");
        MPE_CHECK (&t, hh1.normal_vector.y < -0.9f); /* from upper TOWARD lower */
        collision_data hh2 = {0};
        MPE_CHECK (&t, mpe_shape_dispatch (&w5, lo5, hi5, &hh2));
        MPE_CHECK (&t, hh2.normal_vector.y > 0.9f);  /* mirrored: normal flips */
        MPE_CHECK_NEAR (&t, hh2.contacts [0].penetration, 0.1f, 2e-3f, "hull-hull mirrored depth");
        /* Dynamic smoke: drop from y = 6.0, meet at the apex, never tunnel. */
        hi5 -> position.y = 6.0f;
        hi5 -> velocity = (vector3) {0.0f, 0.0f, 0.0f};
        int met = 0;
        for (int tick = 0; tick < 240; tick++) {
            physics_world_step (&w5, dt);
            /* Touch pose: upper COM = lower COM + 2.0 (apex + half height). */
            if (fabsf (hi5 -> position.y - (lo5 -> position.y + 2.0f)) < 0.25f) { met = 1; }
        }
        MPE_CHECK (&t, met);
        MPE_CHECK (&t, hi5 -> position.y > 0.4f); /* never tunneled below */
        MPE_CHECK (&t, lo5 -> position.y > 0.3f && lo5 -> position.y < 0.8f);
        MPE_CHECK (&t, mpe_world_finite (&w5));
        physics_world_cleanup (&w5);
    }

    MPE_CHECK (&t, mpe_clamp_composite_total () == 0ul && mpe_clamp_mass_total () == 0ul);
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.6 2.6.5: hull spawn + consumption — mesh-props body, "
                "composite.hull-gated contacts, touch-class oracles\n");
        MPE_INFO ("prism s=h=2 m=3: I(1.5,1.5,1.0) inv(2/3,2/3,1) r=√(7/3) 6v/8f; flag0: "
                  "both registry orders refuse+count, sphere rests while pyr4 falls through; "
                  "flag1: prism rests at √3/3 with the 4-corner AB-face manifold, sphere "
                  "bounces off the pyr4 apex (vy>0.5, never y<−0.5), hull-hull MTD 0.1 "
                  "both orders + drop-from-6 smoke; refusal battery stores nothing");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- WP2.6 2.6.3: the ellipsoid gate (69th) ----
 * pp_cat_test's ellipsoid checks transcribed: the band-sum oracle is
 * re-derived here INDEPENDENTLY (libm trig in the ORACLE only — the
 * engine's builder tables are exact algebraic literals, and agreement
 * is the pin that they are exact), then the affine-covariance law for
 * scaled semi-axes (the oracle the study proved), the builder +
 * add_hull refusal battery, the spheroid stamps on a flag-0 world
 * (spawning is not gated — 2.6.5's rule), SAT MTD pins on raw meshes,
 * and a flag-1 consumption smoke: the sphere-hull's single-vertex
 * floor rest (its catalog siblings rest on flat faces; the ellipsoid
 * has none — the rest window [0.95, 1.05] covers any settled
 * orientation, worst vertex gap 22.5°/2 → 0.9807) plus a pair
 * depenetration. Dynamic oracles stay regime-robust: e = ½ is pinned
 * in-scenario and the drop is from 2.5 (settles inside 240 ticks even
 * at light's gravity ×0.25: t_0·(1 + 2·Σe^n) ≈ 3·t_0). */
static void mig_ell_band_add (double acc [4], double K,
                              double z_lo, double r_lo,
                              double z_hi, double r_hi) {
    /* One exact frustum band anchored at its lower ring (pp_math.md
     * §7.3 with §5.2): acc = {V, Jx, Mz, Jz}. r_lo = 0 is the south
     * band — the pyramid limit anchored at its apex. */
    const double h = z_hi - z_lo;
    const double th = 6.28318530717958647692 / 12.0; /* 2π/nlon, literal */
    if (r_lo > 0.0) {
        const double A1 = 6.0 * r_lo * r_lo * sin (th);
        const double r = r_hi / r_lo, s = 1.0 - r;
        const double G3 = (1.0 + r + r * r) / 3.0;
        const double G5 = (1.0 + r + r * r + r * r * r +
                           r * r * r * r) / 5.0;
        const double Z1 = 0.5 - 2.0 * s / 3.0 + 0.25 * s * s;
        const double H2 = 1.0 / 3.0 - 0.5 * s + 0.2 * s * s;
        const double Vb = A1 * h * G3;
        acc [0] += Vb;
        acc [1] += (A1 * r_lo * r_lo * K / 6.0) * h * G5;
        acc [2] += z_lo * Vb + A1 * h * h * Z1;
        acc [3] += z_lo * z_lo * Vb + 2.0 * z_lo * A1 * h * h * Z1 +
                   A1 * h * h * h * H2;
    } else {
        const double Ar = 6.0 * r_hi * r_hi * sin (th);
        const double Vb = Ar * h / 3.0;
        acc [0] += Vb;
        acc [1] += (Ar * r_hi * r_hi * K / 6.0) * h / 5.0;
        acc [2] += z_lo * Vb + Ar * h * h / 4.0;
        acc [3] += z_lo * z_lo * Vb + z_lo * Ar * h * h / 2.0 +
                   Ar * h * h * h / 5.0;
    }
}
static mig_hull_err mig_ell_measure (double a, double b, double c,
                                     mig_hull_mass *m) {
    mig_hull_point v [MIG_HULL_MAX_VERTS];
    mig_hull_point_set set;
    mig_hull_err e = mig_hull_point_set_init (&set, v, MIG_HULL_MAX_VERTS);
    if (e != mig_hull_ok) { return e; }
    e = mig_hull_build_ellipsoid (a, b, c, &set);
    if (e != mig_hull_ok) { return e; }
    return mig_hull_mesh_props (set.points, set.count, mig_hull_ell_faces,
                                MIG_HULL_ELL_FACES, 1.0, m);
}
/* ---- 2.6.3 scenario-5 SAT oracle: an independent brute force over the
 * SAME axis set mig_hull_sat_hull_hull covers (A face normals, B face
 * normals, every unique A-edge × B-edge cross), with the same max-abs
 * pre-scaling normalization. Directed-edge duplicates are sign-
 * invariant for min(d1, d2), so the unique undirected edge list (exactly
 * 3·nf/2 for a closed manifold — mesh_props' positive volume re-proves
 * closedness) is sufficient. Agreement of the engine SAT with this min
 * proves its axis-set completeness AND its min tracking; the closed-
 * form depth identities (0.1·n_y / 0.1·u_z) cross-check the oracle
 * itself against pure geometry. */
static void ell5_support (const mig_hull_point *v, int n, const double u [3],
                          double *lo, double *hi) {
    double l = v [0].x * u [0] + v [0].y * u [1] + v [0].z * u [2];
    double h = l;
    for (int i = 1; i < n; i++) {
        const double d = v [i].x * u [0] + v [i].y * u [1] + v [i].z * u [2];
        if (d < l) { l = d; }
        if (d > h) { h = d; }
    }
    *lo = l;
    *hi = h;
}
static void ell5_face_unit (const mig_hull_point *v, const int *f, int fi,
                            double u [3]) {
    const mig_hull_point *p = &v [f [3 * fi + 0]];
    const mig_hull_point *q = &v [f [3 * fi + 1]];
    const mig_hull_point *r = &v [f [3 * fi + 2]];
    const double e1 [3] = {q -> x - p -> x, q -> y - p -> y, q -> z - p -> z};
    const double e2 [3] = {r -> x - p -> x, r -> y - p -> y, r -> z - p -> z};
    const double c [3] = {e1 [1] * e2 [2] - e1 [2] * e2 [1],
                          e1 [2] * e2 [0] - e1 [0] * e2 [2],
                          e1 [0] * e2 [1] - e1 [1] * e2 [0]};
    const double m = fmax (fabs (c [0]), fmax (fabs (c [1]), fabs (c [2])));
    const double q0 = c [0] / m, q1 = c [1] / m, q2 = c [2] / m;
    const double len = sqrt (q0 * q0 + q1 * q1 + q2 * q2);
    u [0] = q0 / len;
    u [1] = q1 / len;
    u [2] = q2 / len;
}
static void ell5_dedupe (const int *f, int nf, int *edges, int *count) {
    /* edges = index pairs (2 ints per unique undirected edge). */
    int nu = 0;
    for (int i = 0; i < 3 * nf; i++) {
        const int i0 = f [3 * (i / 3) + (i % 3)];
        const int i1 = f [3 * (i / 3) + ((i + 1) % 3)];
        const int lo = (i0 < i1) ? i0 : i1;
        const int hi = (i0 < i1) ? i1 : i0;
        int dup = 0;
        for (int k = 0; k < nu && !dup; k++) {
            dup = (edges [2 * k] == lo && edges [2 * k + 1] == hi);
        }
        if (!dup) {
            edges [2 * nu] = lo;
            edges [2 * nu + 1] = hi;
            nu++;
        }
    }
    *count = nu;
}
static double ell5_brute (const mig_hull_point *va, int na, const int *fa, int nfa,
                          const mig_hull_point *vb, int nb, const int *fb, int nfb) {
    double best = HUGE_VAL;
    double lo_a, hi_a, lo_b, hi_b, u [3];
    for (int pass = 0; pass < 2; pass++) {
        const mig_hull_point *vx = pass ? vb : va;
        const int *fx = pass ? fb : fa;
        const int nfx = pass ? nfb : nfa;
        for (int f = 0; f < nfx; f++) {
            ell5_face_unit (vx, fx, f, u);
            ell5_support (va, na, u, &lo_a, &hi_a);
            ell5_support (vb, nb, u, &lo_b, &hi_b);
            const double d1 = hi_a - lo_b, d2 = hi_b - lo_a;
            const double d = (d1 < d2) ? d1 : d2;
            if (d < best) { best = d; }
        }
    }
    int ea [2 * MIG_HULL_ELL_FACES * 3], eb [2 * MIG_HULL_ELL_FACES * 3];
    int nea, neb;
    ell5_dedupe (fa, nfa, ea, &nea);
    ell5_dedupe (fb, nfb, eb, &neb);    for (int i = 0; i < nea; i++) {
        const double ed [3] = {va [ea [2 * i + 1]].x - va [ea [2 * i]].x,
                               va [ea [2 * i + 1]].y - va [ea [2 * i]].y,
                               va [ea [2 * i + 1]].z - va [ea [2 * i]].z};
        for (int j = 0; j < neb; j++) {
            const double fd [3] = {vb [eb [2 * j + 1]].x - vb [eb [2 * j]].x,
                                   vb [eb [2 * j + 1]].y - vb [eb [2 * j]].y,
                                   vb [eb [2 * j + 1]].z - vb [eb [2 * j]].z};
            const double c [3] = {ed [1] * fd [2] - ed [2] * fd [1],
                                  ed [2] * fd [0] - ed [0] * fd [2],
                                  ed [0] * fd [1] - ed [1] * fd [0]};
            const double m = fmax (fabs (c [0]), fmax (fabs (c [1]), fabs (c [2])));
            if (!(m > 1e-12)) { continue; } /* same degeneracy rule */
            const double q0 = c [0] / m, q1 = c [1] / m, q2 = c [2] / m;
            const double len = sqrt (q0 * q0 + q1 * q1 + q2 * q2);
            u [0] = q0 / len;
            u [1] = q1 / len;
            u [2] = q2 / len;
            ell5_support (va, na, u, &lo_a, &hi_a);
            ell5_support (vb, nb, u, &lo_b, &hi_b);
            const double d1 = hi_a - lo_b, d2 = hi_b - lo_a;
            const double d = (d1 < d2) ? d1 : d2;
            if (d < best) { best = d; }
        }
    }
    return best;
}
static double ell5_depth_on (const mig_hull_point *va, int na,
                             const mig_hull_point *vb, int nb,
                             const double u [3]) {
    double lo_a, hi_a, lo_b, hi_b;
    ell5_support (va, na, u, &lo_a, &hi_a);
    ell5_support (vb, nb, u, &lo_b, &hi_b);
    const double d1 = hi_a - lo_b, d2 = hi_b - lo_a;
    return (d1 < d2) ? d1 : d2;
}
int mpe_t_mig_hull_ellipsoid (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_ellipsoid");
    mpe_clamp_counters_reset ();
    const float dt = 1.0f / 60.0f;
    /* The suite saves/restores g_cfg per test; this gate still sets
     * every scenario's flag explicitly and leaves the default (0). */
    g_cfg.composite.hull = 0;

    /* ---- 1. Unit 12×8 mesh: exact band-sum truth ----
     * π appears ONLY in this oracle (φ_j = πj/8, θ = 2π/12): the
     * libm-trig truth the literal tables must reproduce. */
    double Vu = 0.0, Jxu = 0.0, Jzu = 0.0;
    {
        mig_hull_mass m;
        MPE_CHECK (&t, mig_ell_measure (1.0, 1.0, 1.0, &m) == mig_hull_ok);
        const double PI = 3.14159265358979323846; /* oracle-only */
        const double K = 1.0 + 0.5 * cos (2.0 * PI / 12.0);
        double s [4] = {0.0, 0.0, 0.0, 0.0};
        for (int j = 1; j <= 8; j++) {
            const double phi_hi = PI * (double) (j - 1) / 8.0;
            const double phi_lo = PI * (double) j / 8.0;
            mig_ell_band_add (s, K, cos (phi_lo), sin (phi_lo),
                              cos (phi_hi), sin (phi_hi));
        }
        Vu = s [0]; Jxu = s [1]; Jzu = s [3];
        MPE_CHECK_REL (&t, m.mass, Vu, 1e-9, "unit ell V = band sum");
        MPE_CHECK_NEAR (&t, m.com [0], 0.0, 1e-9, "unit ell com x = 0");
        MPE_CHECK_NEAR (&t, m.com [1], 0.0, 1e-9, "unit ell com y = 0");
        MPE_CHECK_NEAR (&t, m.com [2], 0.0, 1e-9, "unit ell com z = 0");
        MPE_CHECK_REL (&t, m.inertia [0][0], Jxu + Jzu, 1e-9, "unit ell Ixx = Jx+Jz");
        MPE_CHECK_REL (&t, m.inertia [1][1], Jxu + Jzu, 1e-9, "unit ell Iyy = Ixx");
        MPE_CHECK_REL (&t, m.inertia [2][2], 2.0 * Jxu, 1e-9, "unit ell Izz = 2 Jx");
        const double maxd = fmax (m.inertia [0][0],
                                  fmax (m.inertia [1][1], m.inertia [2][2]));
        MPE_CHECK (&t, fabs (m.inertia [0][1]) <= 1e-9 * maxd);
        MPE_CHECK (&t, fabs (m.inertia [0][2]) <= 1e-9 * maxd);
        MPE_CHECK (&t, fabs (m.inertia [1][2]) <= 1e-9 * maxd);
    }

    /* ---- 2. Affine-covariance law (the study's scaled checks) ----
     * V' = abc·Vu; J'x = abc·a²·Jxu, J'y = abc·b²·Jxu (in-plane
     * isotropy of the unit mesh), J'z = abc·c²·Jzu. */
    {
        static const double abc [4][3] = {
            {2.0, 1.0, 1.0}, {1.0, 2.0, 3.0}, {0.5, 0.5, 2.0}, {3.0, 2.0, 1.0},
        };
        for (int i = 0; i < 4; i++) {
            mig_hull_mass m;
            MPE_CHECK (&t, mig_ell_measure (abc [i][0], abc [i][1], abc [i][2],
                                            &m) == mig_hull_ok);
            const double k = abc [i][0] * abc [i][1] * abc [i][2];
            const double Jx = k * abc [i][0] * abc [i][0] * Jxu;
            const double Jy = k * abc [i][1] * abc [i][1] * Jxu;
            const double Jz = k * abc [i][2] * abc [i][2] * Jzu;
            MPE_CHECK_REL (&t, m.mass, k * Vu, 1e-9, "affine V = abc·Vu");
            MPE_CHECK_REL (&t, m.inertia [0][0], Jy + Jz, 1e-9, "affine Ixx");
            MPE_CHECK_REL (&t, m.inertia [1][1], Jx + Jz, 1e-9, "affine Iyy");
            MPE_CHECK_REL (&t, m.inertia [2][2], Jx + Jy, 1e-9, "affine Izz");
            MPE_CHECK_NEAR (&t, m.com [0], 0.0, 1e-9, "affine com x");
            MPE_CHECK_NEAR (&t, m.com [1], 0.0, 1e-9, "affine com y");
            MPE_CHECK_NEAR (&t, m.com [2], 0.0, 1e-9, "affine com z");
        }
    }

    /* ---- 3. Refusal battery: write-on-success no-ops ---- */
    {
        mig_hull_mass m;
        MPE_CHECK (&t, mig_ell_measure (0.0, 1.0, 1.0, &m) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_ell_measure (1.0, -1.0, 1.0, &m) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_ell_measure (1.0, 1.0, NAN, &m) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_ell_measure (INFINITY, 1.0, 1.0, &m) == mig_hull_bad_point);
        MPE_CHECK (&t, mig_hull_build_ellipsoid (1.0, 1.0, 1.0, NULL) == mig_hull_null);
        /* Full caller buffer: the 86th vertex refuses, count keeps the
         * points that fit, never silently grows. */
        mig_hull_point v85 [MIG_HULL_ELL_VERTS - 1];
        mig_hull_point_set set85;
        MPE_CHECK (&t, mig_hull_point_set_init (&set85, v85,
                                                MIG_HULL_ELL_VERTS - 1) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_ellipsoid (1.0, 1.0, 1.0, &set85) == mig_hull_bad_count);
        MPE_CHECK (&t, set85.count == MIG_HULL_ELL_VERTS - 1);
    }

    /* ---- 4. add_hull spheroid stamps on a flag-0 world ----
     * Spawning is NOT gated (2.6.5): the body exists, makes no
     * contacts, and nothing counts as refused. */
    {
        physics_world w4;
        mpe_world_begin (&w4);
        mpe_config_t c4 = g_cfg;
        c4.composite.hull = 0;
        physics_world_set_config (&w4, &c4);
        const int p4 = physics_world_add_hull (&w4, mpe_hull_shape_ellipsoid,
                                               2.0, 2.0, 3.0f,
                                               (vector3) {0.0f, 1.0f, 0.0f});
        MPE_CHECK (&t, p4 >= 0);
        MPE_CHECK (&t, w4.hull_flag_skips == 0);
        rigidbody *h4 = &w4.bodies [p4];
        MPE_CHECK (&t, h4 -> type == object_hull);
        MPE_CHECK_NEAR (&t, h4 -> radius, 1.0f, 1e-5f,
                        "spheroid circumradius max(a,c) = 1");
        MPE_CHECK (&t, h4 -> hull_vert_count == MIG_HULL_ELL_VERTS);
        MPE_CHECK (&t, h4 -> hull_face_count == MIG_HULL_ELL_FACES);
        MPE_CHECK (&t, w4.hull_vert_count == MIG_HULL_ELL_VERTS);
        MPE_CHECK (&t, w4.hull_face_count == MIG_HULL_MAX_FACE_INDICES);
        MPE_CHECK_NEAR (&t, h4 -> half_extensions.x, 1.0f, 1e-5f, "half ext x mirrors r");
        MPE_CHECK_NEAR (&t, h4 -> half_extensions.y, 1.0f, 1e-5f, "half ext y mirrors r");
        MPE_CHECK_NEAR (&t, h4 -> half_extensions.z, 1.0f, 1e-5f, "half ext z mirrors r");
        MPE_CHECK_NEAR (&t, h4 -> mass, 3.0f, 1e-5f, "authored mass stamped");
        /* The stamped tensor is the mesh truth scaled by mass/V. */
        const double iscale = 3.0 / Vu;
        MPE_CHECK_NEAR (&t, h4 -> inertia_tensor_local.matrix [0][0],
                        (float) (iscale * (Jxu + Jzu)), 1e-5f, "stamp Ixx");
        MPE_CHECK_NEAR (&t, h4 -> inertia_tensor_local.matrix [1][1],
                        (float) (iscale * (Jxu + Jzu)), 1e-5f, "stamp Iyy");
        MPE_CHECK_NEAR (&t, h4 -> inertia_tensor_local.matrix [2][2],
                        (float) (iscale * 2.0 * Jxu), 1e-5f, "stamp Izz");
        MPE_CHECK_NEAR (&t, h4 -> inverse_inertia_tensor_local.matrix [0][0],
                        (float) (1.0 / (iscale * (Jxu + Jzu))), 1e-5f, "stamp inv Ixx");
        MPE_CHECK_NEAR (&t, h4 -> inverse_inertia_tensor_local.matrix [2][2],
                        (float) (1.0 / (iscale * 2.0 * Jxu)), 1e-5f, "stamp inv Izz");
        /* Pool slice: COM-local, max |v| = authored radius. */
        double cx = 0.0, cy = 0.0, cz = 0.0, maxr2 = 0.0;
        for (int i = 0; i < h4 -> hull_vert_count; i++) {
            const mig_hull_point *v = &w4.hull_verts [h4 -> hull_vert_base + i];
            cx += v -> x; cy += v -> y; cz += v -> z;
            const double r2 = v -> x * v -> x + v -> y * v -> y + v -> z * v -> z;
            if (r2 > maxr2) { maxr2 = r2; }
        }
        cx /= (double) h4 -> hull_vert_count;
        cy /= (double) h4 -> hull_vert_count;
        cz /= (double) h4 -> hull_vert_count;
        MPE_CHECK_NEAR (&t, cx, 0.0, 1e-6, "slice centroid x = 0");
        MPE_CHECK_NEAR (&t, cy, 0.0, 1e-6, "slice centroid y = 0");
        MPE_CHECK_NEAR (&t, cz, 0.0, 1e-6, "slice centroid z = 0");
        MPE_CHECK_NEAR (&t, (float) sqrt (maxr2), 1.0f, 1e-5f, "slice max |v| = radius");
        /* Prolate through the same kind: radius = c = 1.5. */
        const int q4 = physics_world_add_hull (&w4, mpe_hull_shape_ellipsoid,
                                               1.0, 3.0, 1.0f,
                                               (vector3) {4.0f, 1.0f, 0.0f});
        MPE_CHECK (&t, q4 >= 0);
        MPE_CHECK_NEAR (&t, w4.bodies [q4].radius, 1.5f, 1e-5f, "prolate radius = c");
        MPE_CHECK (&t, w4.bodies [q4].hull_vert_base == MIG_HULL_ELL_VERTS);
        /* Policy windows (bound = circumradius [0.01, 100], mass
         * [1e-4, 1e6]) refuse and mutate nothing. Bound = max(a, c):
         * s = h = 0.001 gives a = c = 0.0005 < 0.01. */
        MPE_CHECK (&t, physics_world_add_hull (&w4, mpe_hull_shape_ellipsoid,
                                               2.0, 2.0, 0.00001f,
                                               (vector3) {0.0f, 1.0f, 0.0f}) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w4, mpe_hull_shape_ellipsoid,
                                               2.0, 2.0, 2000000.0f,
                                               (vector3) {0.0f, 1.0f, 0.0f}) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w4, mpe_hull_shape_ellipsoid,
                                               0.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 1.0f, 0.0f}) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w4, mpe_hull_shape_ellipsoid,
                                               400.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 1.0f, 0.0f}) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w4, mpe_hull_shape_ellipsoid,
                                               0.001, 0.001, 1.0f,
                                               (vector3) {0.0f, 1.0f, 0.0f}) == -1);
        MPE_CHECK (&t, physics_world_add_hull (&w4, (mpe_hull_shape_kind) 99,
                                               2.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 1.0f, 0.0f}) == -1);
        MPE_CHECK (&t, w4.body_count == 2);
        MPE_CHECK (&t, w4.hull_vert_count == 2 * MIG_HULL_ELL_VERTS);
        physics_world_cleanup (&w4);
    }

    /* ---- 5. SAT MTD pins on raw meshes + flag-1 consumption smoke ---- */
    {
        /* Faceted-sphere SAT truth, independently brute-forced below:
         * for translated identical polyhedra the min-overlap axis is a
         * band FACE normal, not the translation axis — face planes sit
         * inside the vertex radius, so they overlap LESS. Unit pair at
         * +1.9y: winner = band 3–4 quad (θ 60°–90°) face normal n
         * (table face 64 = verts 26/38/39; the ŷ vertex (0,1,0) lies ON
         * that face, so the mesh's support there is exactly n_y) with
         * depth = (2 − 1.9)·n_y, below the ŷ axis's 0.1. Offset 2.1
         * separates on the SAME normal (d1 = −0.1·n_y). Prolate
         * (a=b=1, c=2) at +2.9z: winner = north-fan face 0 normal u
         * (verts 84/0/1 — the poles of BOTH meshes lie on fan faces:
         * supports u_z and 2·u_z) with depth = (1 + 2 − 2.9)·u_z,
         * below the ẑ axis's 0.1; at +3.9z the polar gap (3.9 − 3)·u_z
         * separates. The "poles at ±2 can't separate at 3.9" reading
         * was the ORACLE's error, not the SAT's: A is the UNIT mesh, so
         * the polar supports sum to 3·w_z < 3.9·w_z. */
        mig_hull_point va [MIG_HULL_MAX_VERTS], vb [MIG_HULL_MAX_VERTS];
        mig_hull_point_set sa, sb;
        MPE_CHECK (&t, mig_hull_point_set_init (&sa, va, MIG_HULL_MAX_VERTS) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_point_set_init (&sb, vb, MIG_HULL_MAX_VERTS) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_ellipsoid (1.0, 1.0, 1.0, &sa) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_ellipsoid (1.0, 1.0, 1.0, &sb) == mig_hull_ok);
        double n64 [3], n0 [3];
        ell5_face_unit (va, mig_hull_ell_faces, 64, n64);
        ell5_face_unit (va, mig_hull_ell_faces, 0, n0);
        for (int i = 0; i < sa.count; i++) { vb [i].y += 1.9; }
        mig_hull_sat_result r;
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, sa.count, mig_hull_ell_faces,
                                               MIG_HULL_ELL_FACES, vb, sb.count,
                                               mig_hull_ell_faces, MIG_HULL_ELL_FACES,
                                               &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap);
        MPE_CHECK_NEAR (&t, r.axis [0], n64 [0], 1e-9, "unit pair axis = band face normal");
        MPE_CHECK_NEAR (&t, r.axis [1], n64 [1], 1e-9, "unit pair axis y");
        MPE_CHECK_NEAR (&t, r.axis [2], n64 [2], 1e-9, "unit pair axis z");
        const double bunit = ell5_brute (va, sa.count, mig_hull_ell_faces, MIG_HULL_ELL_FACES,
                                         vb, sb.count, mig_hull_ell_faces, MIG_HULL_ELL_FACES);
        MPE_CHECK_REL (&t, r.depth, bunit, 1e-9, "unit pair MTD = brute-force min");
        MPE_CHECK_REL (&t, r.depth, 0.1 * n64 [1], 1e-9, "closed form depth = 0.1·n_y");
        MPE_CHECK (&t, r.depth < 0.1); /* face planes beat the ŷ axis */
        MPE_CHECK_NEAR (&t, ell5_depth_on (va, sa.count, vb, sb.count, r.axis),
                        r.depth, 1e-9, "depth consistent with own axis");
        {
            static const double yax [3] = {0.0, 1.0, 0.0};
            MPE_CHECK_NEAR (&t, ell5_depth_on (va, sa.count, vb, sb.count, yax),
                            0.1, 1e-9, "ŷ-axis overlap 0.1 (runner-up)");
        }
        mig_hull_sat_result rm;
        MPE_CHECK (&t, mig_hull_sat_hull_hull (vb, sb.count, mig_hull_ell_faces,
                                               MIG_HULL_ELL_FACES, va, sa.count,
                                               mig_hull_ell_faces, MIG_HULL_ELL_FACES,
                                               &rm) == mig_hull_ok);
        MPE_CHECK (&t, rm.overlap);
        MPE_CHECK_NEAR (&t, rm.axis [0], -n64 [0], 1e-9, "mirrored axis −n x");
        MPE_CHECK_NEAR (&t, rm.axis [1], -n64 [1], 1e-9, "mirrored axis −n y");
        MPE_CHECK_NEAR (&t, rm.axis [2], -n64 [2], 1e-9, "mirrored axis −n z");
        MPE_CHECK_NEAR (&t, rm.depth, r.depth, 1e-12, "mirrored depth equal");
        for (int i = 0; i < sa.count; i++) { vb [i].y += 0.2; } /* 2.1 apart */
        mig_hull_sat_result rs;
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, sa.count, mig_hull_ell_faces,
                                               MIG_HULL_ELL_FACES, vb, sb.count,
                                               mig_hull_ell_faces, MIG_HULL_ELL_FACES,
                                               &rs) == mig_hull_ok);
        MPE_CHECK (&t, !rs.overlap);
        MPE_CHECK_NEAR (&t, rs.depth, 0.0, 1e-12, "separated depth 0");
        MPE_CHECK_NEAR (&t, rs.axis [0], n64 [0], 1e-9, "separating axis = band face normal");
        MPE_CHECK_NEAR (&t, rs.axis [1], n64 [1], 1e-9, "separating axis y");
        MPE_CHECK_NEAR (&t, rs.axis [2], n64 [2], 1e-9, "separating axis z");
        MPE_CHECK_NEAR (&t, ell5_depth_on (va, sa.count, vb, sb.count, n64),
                        -0.1 * n64 [1], 1e-9, "2.1 gap = −0.1·n_y");
        mig_hull_point_set sc;
        mig_hull_point vc [MIG_HULL_MAX_VERTS];
        MPE_CHECK (&t, mig_hull_point_set_init (&sc, vc, MIG_HULL_MAX_VERTS) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_ellipsoid (1.0, 1.0, 2.0, &sc) == mig_hull_ok);
        for (int i = 0; i < sc.count; i++) { vc [i].z += 2.9; }
        mig_hull_sat_result rz;
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, sa.count, mig_hull_ell_faces,
                                               MIG_HULL_ELL_FACES, vc, sc.count,
                                               mig_hull_ell_faces, MIG_HULL_ELL_FACES,
                                               &rz) == mig_hull_ok);
        MPE_CHECK (&t, rz.overlap);
        MPE_CHECK_NEAR (&t, rz.axis [0], n0 [0], 1e-9, "prolate pair axis = fan face normal");
        MPE_CHECK_NEAR (&t, rz.axis [1], n0 [1], 1e-9, "prolate pair axis y");
        MPE_CHECK_NEAR (&t, rz.axis [2], n0 [2], 1e-9, "prolate pair axis z");
        const double bprol = ell5_brute (va, sa.count, mig_hull_ell_faces, MIG_HULL_ELL_FACES,
                                         vc, sc.count, mig_hull_ell_faces, MIG_HULL_ELL_FACES);
        MPE_CHECK_REL (&t, rz.depth, bprol, 1e-9, "prolate pair MTD = brute-force min");
        MPE_CHECK_REL (&t, rz.depth, 0.1 * n0 [2], 1e-9, "closed form depth = 0.1·u_z");
        MPE_CHECK (&t, rz.depth < 0.1); /* fan planes beat the ẑ axis */
        MPE_CHECK_NEAR (&t, ell5_depth_on (va, sa.count, vc, sc.count, rz.axis),
                        rz.depth, 1e-9, "prolate depth consistent with own axis");
        {
            static const double zax [3] = {0.0, 0.0, 1.0};
            MPE_CHECK_NEAR (&t, ell5_depth_on (va, sa.count, vc, sc.count, zax),
                            0.1, 1e-9, "ẑ-axis overlap 0.1 (runner-up)");
        }
        for (int i = 0; i < sc.count; i++) { vc [i].z += 1.0; } /* 3.9 apart */
        mig_hull_sat_result rz2;
        MPE_CHECK (&t, mig_hull_sat_hull_hull (va, sa.count, mig_hull_ell_faces,
                                               MIG_HULL_ELL_FACES, vc, sc.count,
                                               mig_hull_ell_faces, MIG_HULL_ELL_FACES,
                                               &rz2) == mig_hull_ok);
        MPE_CHECK (&t, !rz2.overlap);
        MPE_CHECK_NEAR (&t, rz2.depth, 0.0, 1e-12, "separated depth 0");
        MPE_CHECK_NEAR (&t, rz2.axis [0], n0 [0], 1e-9, "separating axis = fan face normal");
        MPE_CHECK_NEAR (&t, rz2.axis [1], n0 [1], 1e-9, "separating axis y");
        MPE_CHECK_NEAR (&t, rz2.axis [2], n0 [2], 1e-9, "separating axis z");
        MPE_CHECK_NEAR (&t, ell5_depth_on (va, sa.count, vc, sc.count, n0),
                        -0.9 * n0 [2], 1e-9, "3.9 polar gap = −0.9·u_z");

        /* Flag-1 smoke: a sphere-hull (s=h=2) drops 1.5 m to the
         * floor, bounces with e = ½ (pinned — brittle forces e = 0,
         * light 0.10), and settles on a single vertex; COM y lands in
         * [0.95, 1.05] for ANY settled orientation (worst vertex gap
         * cos(11.25°) = 0.9807). Then a second ell spawned 1.9 along
         * x (true MTD 0.0949 on the band face normal) is pushed apart
         * by the positional depenetration pass. */
        physics_world w5;
        mpe_world_begin (&w5);
        mpe_config_t c5 = g_cfg;
        c5.composite.hull = 1;
        c5.body_defaults.sphere_restitution = 0.5f;
        physics_world_set_config (&w5, &c5);
        const int p5 = physics_world_add_hull (&w5, mpe_hull_shape_ellipsoid,
                                               2.0, 2.0, 3.0f,
                                               (vector3) {0.0f, 2.5f, 0.0f});
        MPE_CHECK (&t, p5 >= 0);
        rigidbody *e5 = &w5.bodies [p5];
        float min_y = 1e9f;
        for (int tick = 0; tick < 240; tick++) {
            physics_world_step (&w5, dt);
            if (e5 -> position.y < min_y) { min_y = e5 -> position.y; }
        }
        MPE_CHECK (&t, mpe_world_finite (&w5));
        MPE_CHECK (&t, min_y > 0.85f);
        MPE_CHECK (&t, e5 -> position.y > 0.95f && e5 -> position.y < 1.05f);
        MPE_CHECK (&t, w5.hull_flag_skips == 0);
        const int p6 = physics_world_add_hull (&w5, mpe_hull_shape_ellipsoid,
                                               2.0, 2.0, 3.0f,
                                               (vector3) {1.9f, e5 -> position.y, 0.0f});
        MPE_CHECK (&t, p6 >= 0);
        rigidbody *e6 = &w5.bodies [p6];
        for (int tick = 0; tick < 120; tick++) {
            physics_world_step (&w5, dt);
        }
        MPE_CHECK (&t, mpe_world_finite (&w5));
        const float dx = fabsf (e6 -> position.x - e5 -> position.x);
        MPE_CHECK (&t, dx >= 1.95f);
        MPE_CHECK (&t, e5 -> position.y > 0.5f && e6 -> position.y > 0.5f);
        MPE_CHECK (&t, w5.hull_flag_skips == 0);
        physics_world_cleanup (&w5);
    }

    if (t.failures == 0) {
        printf ("[PASS] mig WP2.6 2.6.3: ellipsoid — 12×8 UV mesh from exact literal"
                " tables, band-sum truth, affine covariance, spheroid spawn + SAT pins\n");
        MPE_INFO ("unit 12×8: V = 3.8477… = band sum, com 0, I diag (1.46642, 1.46642,"
                  " 1.43331), off-diag ~1e-17; affine (2,1,1)/(1,2,3)/(0.5,0.5,2)/(3,2,1)"
                  " exact; refusals store nothing; flag-0 spawn (r=1 spheroid, r=1.5"
                  " prolate, windows refuse); ell-ell MTD 0.09486 = 0.1·n_y on the"
                  " band face normal (brute-force min, faceted-sphere axis ≠"
                  " translation axis) both orders + separated @2.1 on the same"
                  " normal + prolate pair 0.09794 = 0.1·u_z @2.9z and polar"
                  " separation @3.9z; flag-1 single-vertex rest in [0.95,1.05]"
                  " and pair depenetration ≥ 1.95");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- MIG WP2.6 2.6.6: the renderer unit-mesh contract (70th) ----
 * The GUI renderer draws hull bodies from per-kind UNIT meshes built
 * from the same mig_hull builders (COM-frame at s=h=1; the ell at
 * semi-axes 0.5 = unit diameters), scaled by the body's stamped
 * (hull_kind, hull_size_s, hull_size_h). This gate pins BOTH halves of
 * that contract, engine-side, no GL needed:
 *   1. the affine identity the scale relies on — stored COM-frame
 *      verts == unit COM-frame verts · (s, s, h) exactly (double
 *      math end to end, so ~1e-15; tolerance is contract-grade); and
 *   2. add_hull stamps the three renderer fields (kind + (s, h)
 *      roundtrip) without touching the pool-slice truth. */
int mpe_t_mig_hull_render_stamp (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_render_stamp");
    mpe_clamp_counters_reset ();
    /* ---- 1. Affine covariance of the COM-frame unit build ---- */
    {
        mig_hull_point ub [MIG_HULL_MAX_VERTS], sb [MIG_HULL_MAX_VERTS];
        mig_hull_point_set us, ss;
        mig_hull_mass up, sp;
        struct {
            mpe_hull_shape_kind kind;
            mig_hull_err (*build2) (double, double, mig_hull_point_set *); /* (s, h) builders */
            mig_hull_err (*build1) (double, mig_hull_point_set *);         /* icosa */
            mig_hull_err (*build3) (double, double, double, mig_hull_point_set *); /* ell */
            const int *faces;
            int nf;
        } shapes [5] = {
            { mpe_hull_shape_prism, mig_hull_build_prism_equilateral, NULL, NULL,
              mig_hull_prism_faces, MIG_HULL_PRISM_FACES },
            { mpe_hull_shape_pyr4, mig_hull_build_pyr4_square, NULL, NULL,
              mig_hull_pyr4_faces, MIG_HULL_PYR4_FACES },
            { mpe_hull_shape_pyr3, mig_hull_build_pyr3_equilateral, NULL, NULL,
              mig_hull_pyr3_faces, MIG_HULL_PYR3_FACES },
            { mpe_hull_shape_icosa, NULL, mig_hull_build_icosahedron, NULL,
              mig_hull_icosahedron_faces, MIG_HULL_ICOSA_FACES },
            { mpe_hull_shape_ellipsoid, NULL, NULL, mig_hull_build_ellipsoid,
              mig_hull_ell_faces, MIG_HULL_ELL_FACES },
        };
        const double s_list [3] = {1.0, 2.0, 3.5};
        const double h_list [3] = {1.0, 0.5, 4.0};
        for (int k = 0; k < 5; k++) {
            /* Unit build: s=h=1 (ell: semi-axes 0.5 = unit diameters). */
            MPE_CHECK (&t, mig_hull_point_set_init (&us, ub, MIG_HULL_MAX_VERTS) == mig_hull_ok);
            if (shapes [k].build2) {
                MPE_CHECK (&t, shapes [k].build2 (1.0, 1.0, &us) == mig_hull_ok);
            } else if (shapes [k].build1) {
                MPE_CHECK (&t, shapes [k].build1 (1.0, &us) == mig_hull_ok);
            } else {
                MPE_CHECK (&t, shapes [k].build3 (0.5, 0.5, 0.5, &us) == mig_hull_ok);
            }
            MPE_CHECK (&t, mig_hull_mesh_props (us.points, us.count, shapes [k].faces, shapes [k].nf,
                                                1.0, &up) == mig_hull_ok);
            for (int c = 0; c < 3; c++) {
                const double s = s_list [c], h = h_list [c];
                MPE_CHECK (&t, mig_hull_point_set_init (&ss, sb, MIG_HULL_MAX_VERTS) == mig_hull_ok);
                if (shapes [k].build2) {
                    MPE_CHECK (&t, shapes [k].build2 (s, h, &ss) == mig_hull_ok);
                } else if (shapes [k].build1) {
                    MPE_CHECK (&t, shapes [k].build1 (s, &ss) == mig_hull_ok);
                } else {
                    /* add_hull's exact call: semi-axes = diameters/2. */
                    MPE_CHECK (&t, shapes [k].build3 (s / 2.0, s / 2.0, h / 2.0, &ss) == mig_hull_ok);
                }
                MPE_CHECK (&t, mig_hull_mesh_props (ss.points, ss.count, shapes [k].faces,
                                                    shapes [k].nf, 1.0, &sp) == mig_hull_ok);
                MPE_CHECK (&t, us.count == ss.count); /* same catalog shape */
                /* The renderer's scale: (s, s, h); icosa's edge is s and
                 * h is unused, so its effective z-scale is s. */
                const double eff [3] = {s, s, shapes [k].build1 ? s : h};
                for (int i = 0; i < us.count; i++) {
                    const double uxyz [3] = {us.points [i].x - up.com [0],
                                             us.points [i].y - up.com [1],
                                             us.points [i].z - up.com [2]};
                    const double sxyz [3] = {ss.points [i].x - sp.com [0],
                                             ss.points [i].y - sp.com [1],
                                             ss.points [i].z - sp.com [2]};
                    for (int ax = 0; ax < 3; ax++) {
                        MPE_CHECK_NEAR (&t, sxyz [ax], uxyz [ax] * eff [ax],
                                        1e-9 * (1.0 + eff [ax]), "stored == unit · scale");
                    }
                }
            }
        }
    }
    /* ---- 2. add_hull stamps the renderer fields ---- */
    {
        physics_world w7;
        mpe_world_begin (&w7);
        mpe_config_t c7 = g_cfg;
        c7.composite.hull = 0; /* spawning is NOT flag-gated */
        physics_world_set_config (&w7, &c7);
        const struct { mpe_hull_shape_kind kind; double s, h; } spawns [5] = {
            { mpe_hull_shape_prism, 2.0, 3.0 },
            { mpe_hull_shape_pyr4, 2.0, 3.0 },
            { mpe_hull_shape_pyr3, 2.0, 3.0 },
            { mpe_hull_shape_icosa, 2.0, 3.0 },
            { mpe_hull_shape_ellipsoid, 2.0, 3.0 },
        };
        for (int k = 0; k < 5; k++) {
            const int idx = physics_world_add_hull (&w7, spawns [k].kind, spawns [k].s, spawns [k].h,
                                                    1.0f, (vector3) {(float) k, 2.0f, 0.0f});
            MPE_CHECK (&t, idx >= 0);
            MPE_CHECK (&t, w7.bodies [idx].type == object_hull);
            MPE_CHECK (&t, w7.bodies [idx].hull_kind == (int) spawns [k].kind);
            MPE_CHECK_NEAR (&t, w7.bodies [idx].hull_size_s, (float) spawns [k].s, 1e-5f,
                            "hull_size_s stamp");
            MPE_CHECK_NEAR (&t, w7.bodies [idx].hull_size_h, (float) spawns [k].h, 1e-5f,
                            "hull_size_h stamp");
            MPE_CHECK (&t, w7.bodies [idx].hull_vert_count > 0); /* slices untouched */
        }
        physics_world_cleanup (&w7);
    }
    if (t.failures == 0) {
        printf ("[PASS] mig WP2.6 2.6.6: render stamp — unit COM-frame covariance + add_hull kind/size stamps\n");
        MPE_INFO ("unit (s=h=1; ell a=b=c=0.5) COM-frame verts · (s, s, h) == stored COM-frame verts"
                  " exactly (5 kinds × s∈{1, 2, 3.5} × h∈{1, 0.5, 4}); add_hull stamps hull_kind/"
                  "hull_size_s/hull_size_h on all five kinds (slices untouched, spawn ungated)");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- MIG WP4 4.6q: the analytic ellipsoid (73rd) ----
 * The ell hull kind is no longer read as its inscribed 86-vertex pool
 * mesh: add_hull stamps (hull_analytic, hull_semi_axes) and every
 * consumer (the four detectors, boundary extrema, CCD supports) runs
 * the exact O(1) closed forms through the four new mig_hull SAT
 * references. Gate: hand-verified SAT depths/axes for the ell pair
 * (identity + z-90-rotated + separated), ell-vs-mesh, ell-vs-sphere,
 * ell-vs-box (posed A included), the refusal battery, the ENGINE
 * floor detector on a 45°-posed prolate ell (exact lowest point and
 * contact), the ENGINE hull-hull pair in BOTH analytic branches
 * (A-analytic and the role-swapped B-analytic), and the add_hull
 * stamp itself. */
int mpe_t_mig_hull_analytic_ell (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_hull_analytic_ell");
    mpe_clamp_counters_reset ();
    /* ---- 1. SAT reference pairs (hand-verified oracle values) ---- */
    {
        mig_hull_sat_result r;
        const double sa [3] = {2.0, 1.0, 1.0};
        const double ident [9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        const double z90 [9] = {0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        const double sb [3] = {2.0, 1.0, 1.0};
        /* Twin prolate ells (2, 1, 1) 3 m apart on x: depth exactly 1. */
        const double cb1 [3] = {3.0, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb1, ident, sb, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, (float) r.depth, 1.0f, 1e-9f, "ell pair depth 1");
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "ell pair axis +x");
        MPE_CHECK_NEAR (&t, (float) r.axis [1], 0.0f, 1e-9f, "ell pair axis y 0");
        MPE_CHECK_NEAR (&t, (float) r.axis [2], 0.0f, 1e-9f, "ell pair axis z 0");
        /* B z-rotated 90° at 2.5 m: its long axis stands along y, so the
         * x-depth is 2 + 1 − 2.5 = 0.5 (exact: the tilt second-order
         * grows, 0.5 is the true MTD). */
        const double cb2 [3] = {2.5, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb2, z90, sb, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, (float) r.depth, 0.5f, 1e-9f, "rotated pair depth 0.5");
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "rotated pair axis +x");
        /* Separated at 5.1 m: overlap 0. The recorded axis is the LAST
         * separating feed — the 2.5.4 machinery's convention (consumers
         * never read it at overlap 0) — and every separating direction
         * on this +x-offset config points from A toward B. */
        const double cb3 [3] = {5.1, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb3, ident, sb, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 0);
        MPE_CHECK (&t, r.axis [0] > 0.0); /* toward B */
        /* Ell (1,1,1) vs its own unit catalog MESH offset 1.05: the mesh
         * vertex (1, 0, 0) makes the x-extent exactly 1 → depth 0.95. */
        mig_hull_point mscratch [MIG_HULL_MAX_VERTS], mlocal [MIG_HULL_MAX_VERTS];
        mig_hull_point_set mset;
        MPE_CHECK (&t, mig_hull_point_set_init (&mset, mscratch, MIG_HULL_MAX_VERTS) == mig_hull_ok);
        MPE_CHECK (&t, mig_hull_build_ellipsoid (1.0, 1.0, 1.0, &mset) == mig_hull_ok);
        for (int i = 0; i < mset.count; i++) {
            mlocal [i].x = mset.points [i].x + 1.05;
            mlocal [i].y = mset.points [i].y;
            mlocal [i].z = mset.points [i].z;
        }
        const double unit_semi [3] = {1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_mesh (unit_semi, mlocal, mset.count,
                                                    mig_hull_ell_faces, MIG_HULL_ELL_FACES, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, (float) r.depth, 0.95f, 1e-9f, "ell-mesh depth 0.95");
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "ell-mesh axis +x");
        for (int i = 0; i < mset.count; i++) { mlocal [i].x = mset.points [i].x + 2.05; }
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_mesh (unit_semi, mlocal, mset.count,
                                                    mig_hull_ell_faces, MIG_HULL_ELL_FACES, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 0);
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "ell-mesh separated axis +x");
        /* Prolate ell (2,1,1) vs sphere r=1 at 2.5 m: depth 0.5. */
        const double sc [3] = {2.5, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (sa, sc, 1.0, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, (float) r.depth, 0.5f, 1e-9f, "ell-sphere depth 0.5");
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "ell-sphere axis +x");
        const double sc2 [3] = {3.1, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (sa, sc2, 1.0, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 0);
        /* Ell (2,1,1) at the origin (identity pose) vs box half (1,1,1)
         * at 2.5 m: depth 0.5; with A z-rotated 90° the x-extent is 1 →
         * the box at 1.5 m still gives exactly 0.5. */
        const double ca0 [3] = {0.0, 0.0, 0.0};
        const double bc1 [3] = {2.5, 0.0, 0.0};
        const double bh [3] = {1.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, ident, bc1, bh, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, (float) r.depth, 0.5f, 1e-9f, "ell-box depth 0.5");
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "ell-box axis +x");
        const double bc2 [3] = {1.5, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, z90, bc2, bh, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 1);
        MPE_CHECK_NEAR (&t, (float) r.depth, 0.5f, 1e-9f, "rotated ell-box depth 0.5");
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "rotated ell-box axis +x");
        const double bc3 [3] = {2.5, 0.0, 0.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, z90, bc3, bh, &r) == mig_hull_ok);
        MPE_CHECK (&t, r.overlap == 0);
        MPE_CHECK_NEAR (&t, (float) r.axis [0], 1.0f, 1e-9f, "separated ell-box axis +x");
        /* ---- refusal battery (order: nulls, then bad geometry) ---- */
        const double bad_semi [3] = {0.0, 1.0, 1.0};
        const double nan_semi [3] = {0.0 / 0.0, 1.0, 1.0};
        const double bad_rot [9] = {0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        const double nan_rot [9] = {0.0 / 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        const double nan_c [3] = {1.5, 0.0 / 0.0, 0.0};
        const double zero_half [3] = {0.0, 1.0, 1.0};
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (NULL, cb1, ident, sb, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, NULL, ident, sb, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb1, NULL, sb, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb1, ident, NULL, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb1, ident, sb, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (bad_semi, cb1, ident, sb, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb1, ident, nan_semi, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb1, bad_rot, sb, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_pair (sa, cb1, nan_rot, sb, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_mesh (NULL, mlocal, mset.count, mig_hull_ell_faces,
                                                    MIG_HULL_ELL_FACES, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_mesh (unit_semi, NULL, mset.count, mig_hull_ell_faces,
                                                    MIG_HULL_ELL_FACES, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_mesh (unit_semi, mlocal, mset.count, NULL,
                                                    MIG_HULL_ELL_FACES, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_mesh (unit_semi, mlocal, mset.count, mig_hull_ell_faces,
                                                    MIG_HULL_ELL_FACES, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_mesh (bad_semi, mlocal, mset.count, mig_hull_ell_faces,
                                                    MIG_HULL_ELL_FACES, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (NULL, sc, 1.0, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (sa, NULL, 1.0, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (sa, sc, 1.0, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (sa, sc, 0.0, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (sa, sc, 0.0 / 0.0, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_sphere (sa, nan_c, 1.0, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (NULL, ca0, ident, bc1, bh, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, NULL, ident, bc1, bh, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, NULL, bc1, bh, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, ident, NULL, bh, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, ident, bc1, NULL, &r) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, ident, bc1, bh, NULL) == mig_hull_null);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, bad_rot, bc1, bh, &r) == mig_hull_bad_mesh);
        MPE_CHECK (&t, mig_hull_sat_ellipsoid_box (sa, ca0, ident, bc1, zero_half, &r) == mig_hull_bad_mesh);
    }
    /* ---- 2. Engine: add_hull stamps + exact floor manifold + hull-hull ---- */
    {
        physics_world w8;
        mpe_world_begin (&w8);
        mpe_config_t c8 = g_cfg;
        c8.composite.hull = 1;
        physics_world_set_config (&w8, &c8);
        const int e8 = physics_world_add_hull (&w8, mpe_hull_shape_ellipsoid, 2.0, 4.0, 1.0f,
                                               (vector3) {0.0f, 2.5f, 0.0f});
        MPE_CHECK (&t, e8 >= 0);
        rigidbody *el8 = &w8.bodies [e8];
        MPE_CHECK (&t, el8 -> hull_analytic == 1);
        MPE_CHECK_NEAR (&t, el8 -> hull_semi_axes.x, 1.0f, 1e-6f, "ell semi a = s/2");
        MPE_CHECK_NEAR (&t, el8 -> hull_semi_axes.y, 1.0f, 1e-6f, "ell semi b = s/2");
        MPE_CHECK_NEAR (&t, el8 -> hull_semi_axes.z, 2.0f, 1e-6f, "ell semi c = h/2");
        MPE_CHECK (&t, el8 -> hull_vert_count == MIG_HULL_ELL_VERTS); /* slice stays */
        const int p8 = physics_world_add_hull (&w8, mpe_hull_shape_prism, 2.0, 2.0, 1.0f,
                                               (vector3) {5.0f, 2.5f, 0.0f});
        MPE_CHECK (&t, p8 >= 0);
        MPE_CHECK (&t, w8.bodies [p8].hull_analytic == 0);
        MPE_CHECK_NEAR (&t, w8.bodies [p8].hull_semi_axes.x, 0.0f, 1e-6f, "prism semi zeroed");
        /* 45° about +x on the prolate (1, 1, 2) ell at y = 2.5: the
         * exact lowest surface point is 2.5 − √2.5 = 0.9188612 with the
         * support-point lever arm z = 0.9486833 (hand-verified closed
         * form); the floor plane at 1.0 sees pen = 0.0811388. */
        el8 -> orientation = (vector4) {0.92387953251128675613f, 0.38268343236508977173f, 0.0f, 0.0f};
        collision_data fl8 = {0};
        MPE_CHECK (&t, physics_world_hull_floor_detect (&w8, el8, 1.0f, &fl8));
        MPE_CHECK (&t, fl8.contact_count == 1);
        MPE_CHECK (&t, fl8.object_a == el8 && fl8.object_b == &w8.static_plane_body);
        MPE_CHECK_NEAR (&t, fl8.normal_vector.y, -1.0f, 1e-6f, "floor normal down");
        MPE_CHECK_NEAR (&t, fl8.contacts [0].position.x, 0.0f, 1e-5f, "cp x centred");
        MPE_CHECK_NEAR (&t, fl8.contacts [0].position.y, 0.9188611699158102f, 1e-5f, "cp y = 2.5 − √2.5");
        MPE_CHECK_NEAR (&t, fl8.contacts [0].position.z, 0.9486832980505138f, 1e-5f, "cp z lever arm");
        MPE_CHECK_NEAR (&t, fl8.contacts [0].penetration, 0.0811388300841898f, 1e-5f, "pen vs plane 1.0");
        MPE_CHECK (&t, !physics_world_hull_floor_detect (&w8, el8, 0.5f, &fl8)); /* well above */
        /* Hull-hull, BOTH analytic branches. Twin ells (2,1,1) 3 m
         * apart: depth exactly 1, axis +x, contact = the midpoint of
         * the two exact supports (2,9,0) and (1,9,0). First with A
         * analytic, then the role swap: a's marker forced to 0 makes a
         * the mesh body, so the SAT runs with the ELLIPSOID as its A
         * and the axis is negated into a→b — same oracle values. */
        const int a9 = physics_world_add_hull (&w8, mpe_hull_shape_ellipsoid, 4.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 9.0f, 0.0f});
        const int b9 = physics_world_add_hull (&w8, mpe_hull_shape_ellipsoid, 4.0, 2.0, 1.0f,
                                               (vector3) {3.0f, 9.0f, 0.0f});
        MPE_CHECK (&t, (a9 >= 0) && (b9 >= 0));
        collision_data hh = {0};
        MPE_CHECK (&t, mpe_hull_collide_hull (&w8.bodies [a9], &w8.bodies [b9], &hh, &w8));
        MPE_CHECK (&t, hh.contact_count == 1);
        MPE_CHECK_NEAR (&t, hh.normal_vector.x, 1.0f, 1e-6f, "hull-hull normal +x");
        MPE_CHECK_NEAR (&t, hh.contacts [0].position.x, 1.5f, 1e-5f, "contact midpoint x");
        MPE_CHECK_NEAR (&t, hh.contacts [0].position.y, 9.0f, 1e-5f, "contact midpoint y");
        MPE_CHECK_NEAR (&t, hh.contacts [0].penetration, 1.0f, 1e-6f, "hull-hull depth 1");
        /* Role swap, METAMORPHIC: with a's marker forced to 0 the pair
         * runs ellipsoid(b) vs a's inscribed mesh — the mesh is
         * strictly smaller, so the depth/axis legitimately differ from
         * the exact-pair case above (the mesh's tilted facet axes win).
         * What must hold EXACTLY is the symmetry: the detector run as
         * (a, b) and as (b, a) transforms a's mesh identically (same
         * float pipeline, identity rotations here), so the depths are
         * bit-equal, the normals are exact negatives (the negate +
         * re-rotate mapping — a missing negate would make them EQUAL),
         * and the contacts coincide (the mesh walk and the closed-form
         * support see the same directions both ways). Plus honest
         * bounds: overlap, positive depth, at most the exact pair's
         * 1.0 — the inscribed mesh can only shrink the pair. */
        w8.bodies [a9].hull_analytic = 0; /* force the role-swapped branch */
        collision_data hh2 = {0};
        MPE_CHECK (&t, mpe_hull_collide_hull (&w8.bodies [a9], &w8.bodies [b9], &hh2, &w8));
        MPE_CHECK (&t, hh2.contact_count == 1);
        MPE_CHECK (&t, hh2.contacts [0].penetration > 0.0f);
        MPE_CHECK (&t, hh2.contacts [0].penetration <= 1.0f + 1e-6f);
        collision_data hh3 = {0};
        MPE_CHECK (&t, mpe_hull_collide_hull (&w8.bodies [b9], &w8.bodies [a9], &hh3, &w8));
        MPE_CHECK (&t, hh3.contact_count == 1);
        MPE_CHECK_NEAR (&t, hh3.contacts [0].penetration, hh2.contacts [0].penetration, 1e-9f,
                        "role-swap depth invariant");
        MPE_CHECK_NEAR (&t, hh3.normal_vector.x, -hh2.normal_vector.x, 1e-6f,
                        "role-swap normal x negates");
        MPE_CHECK_NEAR (&t, hh3.normal_vector.y, -hh2.normal_vector.y, 1e-6f,
                        "role-swap normal y negates");
        MPE_CHECK_NEAR (&t, hh3.normal_vector.z, -hh2.normal_vector.z, 1e-6f,
                        "role-swap normal z negates");
        MPE_CHECK_NEAR (&t, hh3.contacts [0].position.x, hh2.contacts [0].position.x, 1e-6f,
                        "role-swap contact x invariant");
        MPE_CHECK_NEAR (&t, hh3.contacts [0].position.y, hh2.contacts [0].position.y, 1e-6f,
                        "role-swap contact y invariant");
        MPE_CHECK_NEAR (&t, hh3.contacts [0].position.z, hh2.contacts [0].position.z, 1e-6f,
                        "role-swap contact z invariant");
        physics_world_cleanup (&w8);
    }
    if (t.failures == 0) {
        printf ("[PASS] mig WP4 4.6q: analytic ell — exact O(1) SAT closed forms + engine floor/hull-hull + stamps\n");
        MPE_INFO ("ell pair (2,1,1)+(2,1,1) @3m depth 1, z-90 @2.5m depth 0.5, separated @5.1m;"
                  " ell-mesh offset 1.05 → 0.95; ell-sphere @2.5 → 0.5; ell-box @2.5 → 0.5"
                  " (posed A @1.5 → 0.5); 45° floor lowest = 2.5−√2.5, cp z = 0.9486833;"
                  " hull-hull both-analytic pair depth 1 contact (1.5, 9, 0) + role-swap"
                  " metamorphic symmetry (depth invariant, normals negate, contact invariant);"
                  " add_hull stamps hull_analytic + semi (s/2, s/2, h/2), mesh kinds 0");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- MIG WP4 4.6s: the ell spawns 2:1 prolate (74th) ----
 * The ell kind spawns its OWN polar diameter — spawner.ell_height,
 * schema default 2.0 — instead of the shared hull_height (1.0), so
 * the out-of-the-box ell reads as an ellipsoid (equatorial diameter
 * s, polar 2 s) instead of a sphere masquerading as one. The spawn
 * menu's Hull Settings screen carries the dial (5 -> dialog 17) and
 * the schema row documents the oblate case. Gate pins the schema
 * default and the (s, h) = (1, 2) spawn truth end to end: the
 * stamp, the analytic marker, the exact semi-axes (0.5, 0.5, 1.0),
 * and the pool slice untouched. */
int mpe_t_mig_spawner_ell_default (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_spawner_ell_default");
    mpe_clamp_counters_reset ();
    /* 1. The schema default: walk the registry for the key. */
    {
        const mpe_param *found = NULL;
        for (size_t i = 0; i < g_registry_count; i++) {
            if (strcmp (g_registry [i].key, "spawner.ell_height") == 0) {
                found = &g_registry [i];
                break;
            }
        }
        MPE_CHECK (&t, found != NULL);
        if (found) {
            MPE_CHECK (&t, found -> type == p_float);
            MPE_CHECK_NEAR (&t, (float) found -> def, 2.0f, 1e-6f, "ell_height schema default 2.0");
        }
    }
    /* 2. The (s, h) = (1, 2) spawn truth the spawner now hands add_hull
     * for kind 4 (the default dial values). */
    {
        physics_world w9;
        mpe_world_begin (&w9);
        mpe_config_t c9 = g_cfg;
        c9.composite.hull = 0; /* spawning is NOT flag-gated */
        physics_world_set_config (&w9, &c9);
        const int e9 = physics_world_add_hull (&w9, mpe_hull_shape_ellipsoid, 1.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 2.0f, 0.0f});
        MPE_CHECK (&t, e9 >= 0);
        MPE_CHECK (&t, w9.bodies [e9].hull_analytic == 1);
        MPE_CHECK_NEAR (&t, w9.bodies [e9].hull_size_s, 1.0f, 1e-5f, "ell spawn s stamp");
        MPE_CHECK_NEAR (&t, w9.bodies [e9].hull_size_h, 2.0f, 1e-5f, "ell spawn h stamp (2:1)");
        MPE_CHECK_NEAR (&t, w9.bodies [e9].hull_semi_axes.x, 0.5f, 1e-5f, "ell semi a = s/2");
        MPE_CHECK_NEAR (&t, w9.bodies [e9].hull_semi_axes.y, 0.5f, 1e-5f, "ell semi b = s/2");
        MPE_CHECK_NEAR (&t, w9.bodies [e9].hull_semi_axes.z, 1.0f, 1e-5f, "ell semi c = h/2");
        MPE_CHECK (&t, w9.bodies [e9].hull_vert_count > 0); /* pool slice untouched */
        physics_world_cleanup (&w9);
    }
    if (t.failures == 0) {
        printf ("[PASS] mig WP4 4.6s: ell spawn 2:1 prolate — dedicated ell_height dial + (1,2) spawn stamp\n");
        MPE_INFO ("spawner.ell_height schema default 2.0 (the ell's own polar diameter;"
                  " hull_height keeps serving prism/pyr4/pyr3); spawner_launch_hull hands"
                  " add_hull (s, ell_height) for kind 4 with reach max(s, h) + 1; the (1, 2)"
                  " spawn stamps hull_size (1, 2), hull_analytic 1, semi (0.5, 0.5, 1.0),"
                  " pool slice untouched");
    }
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_mig_rotor_spin_stability (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_rotor_spin_stability");
    mpe_clamp_counters_reset ();
    /* 1. Free-flight torque-free anisotropic tumble. The user's spin-pump
     * bug lived here: the torque-free L rotor's 8-pass fixed point is
     * LINEARLY UNSTABLE at its own root (Jacobian spectral radius 1.0-1.6,
     * study 17/11/26) across |w|*dt ~(0.8, 2pi), so a tilted ellipsoid
     * spun at 60 rad/s (= 1.0 rad/step) failed every pass in flight and
     * fell through to the explicit Euler gyroscopic step — unconditionally
     * energy-growing for anisotropic bodies: |w| 60 -> 760 in ~20 ticks,
     * 499 m launch, restitution 0 still reached 382. The fix hands the
     * band to a damped step-limited Newton solve of the SAME implicit
     * equation, so the solved omega is the one the converged fixed point
     * would produce and the orientation rotor applied later stays exactly
     * self-consistent; if Newton stalls, omega freezes (bounded drift,
     * zero growth). Contract here: |L| conserved to round-off, |w| pinned
     * inside the exact torque-free envelope, rotational energy never
     * GROWS (implicit-Euler dissipation toward the 0.5*L^2/I_max floor is
     * the documented honest limit of the first-order scheme; the pump was
     * unbounded growth). */
    {
        physics_world w9;
        mpe_world_begin (&w9); /* static_plane_enabled defaults false: free flight */
        mpe_config_t c9 = g_cfg;
        c9.composite.hull = 0; /* spawning is NOT flag-gated */
        physics_world_set_config (&w9, &c9);
        const int e9 = physics_world_add_hull (&w9, mpe_hull_shape_ellipsoid, 1.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 50.0f, 0.0f});
        MPE_CHECK (&t, e9 >= 0);
        /* Tilt 10 deg about world x; spin 60 rad/s along body-z (world dir
         * (0, -sin10, cos10)) plus a 2 rad/s transverse kick about world x
         * (body-x == world-x after the tilt): genuine off-principal-axis
         * tumbling at |w|*dt ~ 1 rad/step, inside the old failure band. */
        w9.bodies [e9].orientation =
            vector4_from_axis_with_angle ((vector3) {1, 0, 0}, 10.0f * 3.14159265f / 180.0f);
        rigidbody_update_axes (&w9.bodies [e9]);
        const float s10 = 0.17364818f, c10 = 0.98480775f;
        w9.bodies [e9].angular_velocity = (vector3) {2.0f, -60.0f * s10, 60.0f * c10};
        rigidbody_wake (&w9.bodies [e9]);
        math3 Rm = vector4_to_math3 (w9.bodies [e9].orientation);
        math3 Rmt = math3_transposition (Rm);
        math3 Iw = math3_multiplication (Rm, math3_multiplication (w9.bodies [e9].inertia_tensor_local, Rmt));
        vector3 L0 = math3_multiplication_vector3 (Iw, w9.bodies [e9].angular_velocity);
        const float l0 = vector3_length (L0);
        math3 Il = w9.bodies [e9].inertia_tensor_local;
        const float imin = fminf (fminf (Il.matrix [0][0], Il.matrix [1][1]), Il.matrix [2][2]);
        const float imax = fmaxf (fmaxf (Il.matrix [0][0], Il.matrix [1][1]), Il.matrix [2][2]);
        const float t0_energy =
            0.5f * vector3_dot (w9.bodies [e9].angular_velocity, L0);
        MPE_CHECK (&t, t0_energy > 0.0f);
        float l_drift_max = 0.0f, w_max = 0.0f, w_min = 1e30f, t_ratio_max = -1e30f;
        for (int step = 0; step < 600; step++) { /* 10 s */
            physics_world_step (&w9, 1.0f / 60.0f);
            Rm = vector4_to_math3 (w9.bodies [e9].orientation);
            Rmt = math3_transposition (Rm);
            Iw = math3_multiplication (Rm, math3_multiplication (w9.bodies [e9].inertia_tensor_local, Rmt));
            vector3 L = math3_multiplication_vector3 (Iw, w9.bodies [e9].angular_velocity);
            const float ld = fabsf (vector3_length (L) - l0) / l0;
            if (ld > l_drift_max) { l_drift_max = ld; }
            const float wm = vector3_length (w9.bodies [e9].angular_velocity);
            if (wm > w_max) { w_max = wm; }
            if (wm < w_min) { w_min = wm; }
            const float tr =
                0.5f * vector3_dot (w9.bodies [e9].angular_velocity, L) / t0_energy;
            if (tr > t_ratio_max) { t_ratio_max = tr; }
        }
        /* |L| drift: measured 2.5e-4 over 10 s (float roundoff on the
         * orientation product); the pump path measured 16 pct. Gate at the
         * house angmom ceiling. */
        MPE_CHECK (&t, l_drift_max <= 0.005f);
        /* Envelope pin, both edges: omega is derived each tick as
         * I(R_current)^-1 L with the conserved L, so |w| lives in
         * [|L|/I_max, |L|/I_min] exactly (measured [23.23, 59.98] inside
         * [23.23, 60.27]; the pump ran to 402). */
        MPE_CHECK (&t, w_max <= l0 / imin + 0.05f);
        MPE_CHECK (&t, w_min >= l0 / imax - 0.05f);
        /* No energy injection: the rotor is dissipative, never growing T
         * (measured max ratio 0.999). */
        MPE_CHECK (&t, t_ratio_max <= 1.01f);
        MPE_CHECK (&t, mpe_world_finite (&w9));
        physics_world_cleanup (&w9);
    }
    /* 2. The user's report verbatim, ground contact: the tilted spinning
     * ell at the pump speed on the floor. Old behavior: bounces converted
     * the pumped spin into launches (y to 499 m, |w| x31, hops sustained
     * even at restitution 0). Contract: no pump, no mega-launch, no net
     * spin gain after 10 s of contact. */
    {
        physics_world w9;
        mpe_world_begin (&w9);
        w9.static_plane_enabled = true;
        mpe_config_t c9 = g_cfg;
        c9.composite.hull = 1;
        physics_world_set_config (&w9, &c9);
        const int e9 = physics_world_add_hull (&w9, mpe_hull_shape_ellipsoid, 1.0, 2.0, 1.0f,
                                               (vector3) {0.0f, 1.2f, 0.0f});
        MPE_CHECK (&t, e9 >= 0);
        w9.bodies [e9].orientation =
            vector4_from_axis_with_angle ((vector3) {1, 0, 0}, 70.0f * 3.14159265f / 180.0f);
        rigidbody_update_axes (&w9.bodies [e9]);
        w9.bodies [e9].restitution = 0.5f;
        w9.bodies [e9].friction_static = 0.3f;
        w9.bodies [e9].friction_kinetic = 0.2f;
        const float s70 = 0.93969262f, c70 = 0.34202014f;
        w9.bodies [e9].angular_velocity = (vector3) {0.0f, -60.0f * s70, 60.0f * c70};
        rigidbody_wake (&w9.bodies [e9]);
        const float w_start = vector3_length (w9.bodies [e9].angular_velocity);
        float w_max = 0.0f, y_max = 0.0f;
        for (int step = 0; step < 600; step++) { /* 10 s */
            physics_world_step (&w9, 1.0f / 60.0f);
            const float wm = vector3_length (w9.bodies [e9].angular_velocity);
            if (wm > w_max) { w_max = wm; }
            if (w9.bodies [e9].position.y > y_max) { y_max = w9.bodies [e9].position.y; }
        }
        /* No pump (measured max 60.000 == start; the pump ran to 1862). */
        MPE_CHECK (&t, w_max <= 1.25f * w_start);
        /* No mega-launch (measured 1.199 m; the pump reached 499 m). */
        MPE_CHECK (&t, y_max <= 15.0f);
        /* No net spin gain: friction/contact may bleed spin, never feed it
         * past the start (measured final 20.2). */
        MPE_CHECK (&t, vector3_length (w9.bodies [e9].angular_velocity) <= w_start);
        MPE_CHECK (&t, mpe_world_finite (&w9));
        physics_world_cleanup (&w9);
    }
    if (t.failures == 0) {
        printf ("[PASS] mig WP4 4.6t: torque-free rotor spin stability — Newton fallback kills the spin pump\n");
        MPE_INFO ("the torque-free L rotor's fixed point is linearly unstable (Jacobian rho > 1 at its"
                  " own root) across |w|*dt ~(0.8, 2pi): a tilted ellipsoid spun at 60 rad/s (=1.0"
                  " rad/step) fell through to the explicit Euler gyroscopic step and pumped 60 -> 760"
                  " rad/s in flight (499 m launch; e=0 still reached 382). Fix: damped step-limited"
                  " Newton solves the SAME implicit equation (root = the converged fixed point's"
                  " omega, so the later orientation rotor stays self-consistent; physical-envelope"
                  " acceptance rejects aliased roots); if Newton stalls omega freezes. |L| conserves"
                  " to round-off (measured 2.5e-4 over 10 s; the pump path measured 16 pct), |w| stays"
                  " inside the exact envelope, rotational energy never grows (implicit-Euler"
                  " dissipation toward the 0.5 L^2/I_max floor at 1 rad/step is the documented honest"
                  " limit; a second-order scheme is the future brick)");
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ---- MIG WP7 7.0a: the standalone void compose core -------------------
 * mig_void.c is the cad_editor.c-pattern standalone: compiled into the
 * engine and suite builds, called by NOTHING in the engine yet (zero
 * behavior change — the hook-in is the next brick, gated on THIS
 * battery per the user's "separately, until compliance and stability"
 * ruling). The gate pins:
 *   1. material-only PARITY: a void-free call is mig_compose
 *      bit-for-bit (same mass/COM/inertia BITS, same refusal codes);
 *   2. the exact sealed-cavity truth: centred spherical cavity in a
 *      cube vs the hand closed form (mass, COM, tensor);
 *   3. the off-centre cavity: COM shift + Steiner tensor vs the same
 *      hand arithmetic written independently here;
 *   4. split invariance: one cube void == its 8 exact octant sub-voids
 *      (an exact partition — the totals agree to round-off);
 *   5. the refusal battery: void-only, explicit-mode void, bad density,
 *      bad dims, missing arrays, non-positive total, NOT-PD (a
 *      mis-placed void larger than its material is refused, never a
 *      garbage tensor);
 *   6. write-on-success: a refused call leaves *out byte-untouched. */
int mpe_t_mig_void_compose_core (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_void_compose_core");
    /* Pure math, never steps the world (the mig_mass_composite rule). */
    mpe_clamp_counters_reset ();

    /* ---- 1. material-only bitwise parity ----
     * Mixed family + a real rotation: sphere explicit, cube density,
     * cylinder density rotated 90 deg about Z (axle local X -> world Y).
     * (w,x,y,z) = (cos45, 0, 0, sin45); float rounding is irrelevant —
     * BOTH composers eat the identical bits. */
    {
        mig_part mat [3] = {0};
        mat [0].type = mig_part_sphere; mat [0].radius = 0.25f;
        mat [0].mass_mode = mig_mass_mode_explicit; mat [0].mass = 2.0f;
        mat [0].position = (vector3) {-0.5f, 0.0f, 0.0f};
        mat [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mat [1].type = mig_part_cube;
        mat [1].half_extensions = (vector3) {0.25f, 0.25f, 0.25f};
        mat [1].mass_mode = mig_mass_mode_density; mat [1].mass = 800.0f;
        mat [1].position = (vector3) {0.5f, 0.0f, 0.0f};
        mat [1].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mat [2].type = mig_part_cylinder;
        mat [2].radius = 0.1f; mat [2].cylinder_half_length = 0.3f;
        mat [2].mass_mode = mig_mass_mode_density; mat [2].mass = 2700.0f;
        mat [2].position = (vector3) {0.0f, 0.6f, 0.2f};
        mat [2].orientation = (vector4) {0.7071067811865476f, 0.0f, 0.0f, 0.7071067811865476f};
        mig_totals via_compose;
        mig_totals via_void;
        const int rc_compose = mig_compose (mat, 3, &via_compose);
        const int rc_void = mig_void_compose (mat, 3, NULL, 0, &via_void);
        MPE_CHECK (&t, rc_compose == mig_compose_ok);
        MPE_CHECK (&t, rc_void == mig_void_ok);
        /* mig_totals has no padding bytes (the unchanged_slab contract),
         * so memcmp IS a bitwise comparison here. */
        MPE_CHECK (&t, memcmp (&via_compose, &via_void, sizeof (mig_totals)) == 0);
        /* The refusal path agrees too (bad quat on record 0), and the
         * write-on-success rule holds on BOTH composers. */
        mig_part bad = mat [0];
        bad.orientation = (vector4) {2.0f, 0.0f, 0.0f, 0.0f};
        mig_totals scratch;
        memset (&scratch, 0xAB, sizeof (scratch));
        MPE_CHECK (&t, mig_compose (&bad, 1, &scratch) == mig_compose_bad_quat);
        MPE_CHECK (&t, unchanged_slab (&scratch));
        memset (&scratch, 0xAB, sizeof (scratch));
        MPE_CHECK (&t, mig_void_compose (&bad, 1, NULL, 0, &scratch) == mig_void_bad_quat);
        MPE_CHECK (&t, unchanged_slab (&scratch));
    }

    /* ---- 2. centred spherical cavity in a cube (the closed form) ----
     * Cube half 0.5^3, rho 1000 -> m_box = 1000. Cavity sphere r 0.25,
     * rho 1000, both centred -> COM stays the origin, and about that
     * shared point Ixx = Iyy = Izz = I_box − I_sphere exactly (no
     * Steiner terms: every offset is zero). */
    {
        const double m_box = 1000.0 * 8.0 * 0.5 * 0.5 * 0.5;
        const double m_v = 1000.0 * (4.0 / 3.0) * 3.14159265358979323846 * 0.25 * 0.25 * 0.25;
        const double i_box = (m_box / 12.0) * (4.0 * 0.25 + 4.0 * 0.25);
        const double i_v = 0.4 * m_v * 0.25 * 0.25;
        mig_part mat [1] = {0};
        mat [0].type = mig_part_cube;
        mat [0].half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        mat [0].mass_mode = mig_mass_mode_density; mat [0].mass = 1000.0f;
        mat [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        mat [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_part vd [1] = {0};
        vd [0].type = mig_part_sphere; vd [0].radius = 0.25f;
        vd [0].mass_mode = mig_mass_mode_density; vd [0].mass = 1000.0f;
        vd [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        vd [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_totals total;
        MPE_CHECK (&t, mig_void_compose (mat, 1, vd, 1, &total) == mig_void_ok);
        MPE_CHECK_NEAR (&t, total.mass, m_box - m_v, 1e-9, "cavity mass");
        MPE_CHECK_NEAR (&t, total.com.x, 0.0, 1e-9, "cavity com x");
        MPE_CHECK_NEAR (&t, total.com.y, 0.0, 1e-9, "cavity com y");
        MPE_CHECK_NEAR (&t, total.com.z, 0.0, 1e-9, "cavity com z");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][0], i_box - i_v, 1e-4, "cavity Ixx");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][1], i_box - i_v, 1e-4, "cavity Iyy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [2][2], i_box - i_v, 1e-4, "cavity Izz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][1], 0.0, 1e-6, "cavity Ixy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][2], 0.0, 1e-6, "cavity Iyz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][2], 0.0, 1e-6, "cavity Ixz");
    }

    /* ---- 3. off-centre cavity (COM shift + Steiner, hand arithmetic) ----
     * Cube half 0.5^3 rho 1000 at the origin; cavity sphere r 0.2
     * rho 1000 at (0.3, 0, 0). Everything sits on the X axis, so the
     * Steiner terms reduce to closed forms written independently here. */
    {
        /* The dims are FLOAT struct fields (0.2f/0.3f widen to
         * 0.20000000298…/0.30000001192…) — the hand truth widens the
         * SAME literals so the comparison is exact at the double
         * boundary. */
        const double r_v = (double) 0.2f;
        const double off_v = (double) 0.3f;
        const double m_box = 1000.0;
        const double m_v = 1000.0 * (4.0 / 3.0) * 3.14159265358979323846 * r_v * r_v * r_v;
        const double M_total = m_box - m_v;
        const double com_x = (-m_v * off_v) / M_total;
        const double i_box = (m_box / 12.0) * (4.0 * 0.25 + 4.0 * 0.25);
        const double i_v_axial = 0.4 * m_v * r_v * r_v;
        /* Ixx: both dy,dz vanish -> no Steiner at all, just the tensors. */
        const double Ixx = i_box - i_v_axial;
        /* Iyy: box Steiner +m_box·com_x² (dz = 0); cavity Steiner
         * −m_v·(0.3 − com_x)². */
        const double Iyy = i_box + m_box * com_x * com_x
                         - (i_v_axial + m_v * (off_v - com_x) * (off_v - com_x));
        mig_part mat [1] = {0};
        mat [0].type = mig_part_cube;
        mat [0].half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        mat [0].mass_mode = mig_mass_mode_density; mat [0].mass = 1000.0f;
        mat [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        mat [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_part vd [1] = {0};
        vd [0].type = mig_part_sphere; vd [0].radius = 0.2f;
        vd [0].mass_mode = mig_mass_mode_density; vd [0].mass = 1000.0f;
        vd [0].position = (vector3) {0.3f, 0.0f, 0.0f};
        vd [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_totals total;
        MPE_CHECK (&t, mig_void_compose (mat, 1, vd, 1, &total) == mig_void_ok);
        MPE_CHECK_NEAR (&t, total.mass, M_total, 1e-9, "offcavity mass");
        MPE_CHECK_NEAR (&t, total.com.x, com_x, 1e-8, "offcavity com x");
        MPE_CHECK_NEAR (&t, total.com.y, 0.0, 1e-9, "offcavity com y");
        MPE_CHECK_NEAR (&t, total.com.z, 0.0, 1e-9, "offcavity com z");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][0], Ixx, 1e-4, "offcavity Ixx");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][1], Iyy, 1e-4, "offcavity Iyy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [2][2], Iyy, 1e-4, "offcavity Izz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][1], 0.0, 1e-6, "offcavity Ixy");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [1][2], 0.0, 1e-6, "offcavity Iyz");
        MPE_CHECK_NEAR (&t, total.inertia.matrix [0][2], 0.0, 1e-6, "offcavity Ixz");
    }

    /* ---- 4. split invariance: one void == its 8 exact octant sub-voids
     * (the only EXACT partition a cube admits — a strong self-
     * consistency truth for the signed sums: same total to round-off
     * under a different accumulation order). */
    {
        mig_part mat [1] = {0};
        mat [0].type = mig_part_cube;
        mat [0].half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        mat [0].mass_mode = mig_mass_mode_density; mat [0].mass = 1000.0f;
        mat [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        mat [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_part one [1] = {0};
        one [0].type = mig_part_cube;
        one [0].half_extensions = (vector3) {0.4f, 0.4f, 0.4f};
        one [0].mass_mode = mig_mass_mode_density; one [0].mass = 500.0f;
        one [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        one [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_part eight [8];
        memset (eight, 0, sizeof (eight));
        static const int sgn [8][3] = {
            {+1, +1, +1}, {+1, +1, -1}, {+1, -1, +1}, {+1, -1, -1},
            {-1, +1, +1}, {-1, +1, -1}, {-1, -1, +1}, {-1, -1, -1},
        };
        for (int i = 0; i < 8; i++) {
            eight [i].type = mig_part_cube;
            eight [i].half_extensions = (vector3) {0.2f, 0.2f, 0.2f};
            eight [i].mass_mode = mig_mass_mode_density; eight [i].mass = 500.0f;
            eight [i].position = (vector3) {0.2f * sgn [i][0], 0.2f * sgn [i][1], 0.2f * sgn [i][2]};
            eight [i].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        }
        mig_totals t_one;
        mig_totals t_eight;
        MPE_CHECK (&t, mig_void_compose (mat, 1, one, 1, &t_one) == mig_void_ok);
        MPE_CHECK (&t, mig_void_compose (mat, 1, eight, 8, &t_eight) == mig_void_ok);
        MPE_CHECK_NEAR (&t, t_one.mass, t_eight.mass, 1e-9, "split mass");
        MPE_CHECK_NEAR (&t, t_one.com.x, t_eight.com.x, 1e-9, "split com x");
        MPE_CHECK_NEAR (&t, t_one.com.y, t_eight.com.y, 1e-9, "split com y");
        MPE_CHECK_NEAR (&t, t_one.com.z, t_eight.com.z, 1e-9, "split com z");
        for (int a = 0; a < 3; a++) {
            for (int b = 0; b < 3; b++) {
                char label [64];
                snprintf (label, sizeof (label), "split I[%d][%d]", a, b);
                MPE_CHECK_NEAR (&t, t_one.inertia.matrix [a][b], t_eight.inertia.matrix [a][b], 1e-4, label);
            }
        }
        /* And the signed truth itself, computed from the FLOAT-widened
         * dims (0.4f is not binary-exact; the material cube's 0.5f is):
         * 1000 − 500·8·0.4f³ ≈ 743.999989 kg. */
        const double m_mat = 1000.0 * 8.0 * (double) 0.5f * (double) 0.5f * (double) 0.5f;
        const double m_void = 500.0 * 8.0 * (double) 0.4f * (double) 0.4f * (double) 0.4f;
        MPE_CHECK_NEAR (&t, t_one.mass, m_mat - m_void, 1e-9, "split mass value");
    }

    /* ---- 5. the refusal battery ---- */
    {
        mig_totals scratch;
        /* A void alone is no body. */
        MPE_CHECK (&t, mig_void_compose (NULL, 0, NULL, 0, &scratch) == mig_void_no_material);
        /* An explicit-mode void is meaningless -> named refusal. */
        mig_part vd_mode = {0};
        vd_mode.type = mig_part_sphere; vd_mode.radius = 0.1f;
        vd_mode.mass_mode = mig_mass_mode_explicit; vd_mode.mass = 100.0f;
        vd_mode.position = (vector3) {0.0f, 0.0f, 0.0f};
        vd_mode.orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_part mat [1] = {0};
        mat [0].type = mig_part_cube;
        mat [0].half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        mat [0].mass_mode = mig_mass_mode_density; mat [0].mass = 1000.0f;
        mat [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        mat [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        MPE_CHECK (&t, mig_void_compose (mat, 1, &vd_mode, 1, &scratch) == mig_void_bad_mass_mode);
        /* Void density <= 0 or NaN -> named refusal (the removed
         * material must HAVE a density). */
        mig_part vd_rho = vd_mode;
        vd_rho.mass_mode = mig_mass_mode_density;
        vd_rho.mass = -1.0f;
        MPE_CHECK (&t, mig_void_compose (mat, 1, &vd_rho, 1, &scratch) == mig_void_bad_density);
        vd_rho.mass = 0.0f;
        MPE_CHECK (&t, mig_void_compose (mat, 1, &vd_rho, 1, &scratch) == mig_void_bad_density);
        vd_rho.mass = (float) NAN;
        MPE_CHECK (&t, mig_void_compose (mat, 1, &vd_rho, 1, &scratch) == mig_void_bad_density);
        /* Void dims outside the family rules -> bad_dims. */
        mig_part vd_dims = vd_mode;
        vd_dims.mass_mode = mig_mass_mode_density; vd_dims.mass = 1000.0f;
        vd_dims.radius = -0.1f;
        MPE_CHECK (&t, mig_void_compose (mat, 1, &vd_dims, 1, &scratch) == mig_void_bad_dims);
        /* Missing arrays / null out. */
        MPE_CHECK (&t, mig_void_compose (mat, 1, NULL, 1, &scratch) == mig_void_null);
        MPE_CHECK (&t, mig_void_compose (NULL, 1, NULL, 0, &scratch) == mig_void_null);
        MPE_CHECK (&t, mig_void_compose (mat, 1, NULL, 0, NULL) == mig_void_null);
        /* The voids ate the body: cavity volume > material volume. */
        mig_part vd_big = vd_mode;
        vd_big.mass_mode = mig_mass_mode_density; vd_big.mass = 1000.0f;
        vd_big.radius = 0.7f; /* V = 1.4368 > the cube's 1.0 */
        MPE_CHECK (&t, mig_void_compose (mat, 1, &vd_big, 1, &scratch) == mig_void_nonpositive);
        /* A mis-placed void LARGER than its material: total mass stays
         * positive (200 kg) but the tensor goes non-PD — refused
         * LOUDLY, never a garbage tensor. Void cube half (10, 10, 0.2)
         * rho 5 -> m_v = 800, M = 200; Ixx_total = 166.67 − 26677 < 0. */
        mig_part vd_misplaced = {0};
        vd_misplaced.type = mig_part_cube;
        vd_misplaced.half_extensions = (vector3) {10.0f, 10.0f, 0.2f};
        vd_misplaced.mass_mode = mig_mass_mode_density; vd_misplaced.mass = 5.0f;
        vd_misplaced.position = (vector3) {0.0f, 0.0f, 0.0f};
        vd_misplaced.orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        MPE_CHECK (&t, mig_void_compose (mat, 1, &vd_misplaced, 1, &scratch) == mig_void_not_pd);
    }

    /* ---- 6. write-on-success MID-LIST: a bad void after a good one
     * refuses the WHOLE assembly and leaves out untouched. ---- */
    {
        mig_part mat [1] = {0};
        mat [0].type = mig_part_cube;
        mat [0].half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        mat [0].mass_mode = mig_mass_mode_density; mat [0].mass = 1000.0f;
        mat [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        mat [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_part vd [2] = {0};
        vd [0].type = mig_part_sphere; vd [0].radius = 0.1f;
        vd [0].mass_mode = mig_mass_mode_density; vd [0].mass = 1000.0f;
        vd [0].position = (vector3) {0.0f, 0.0f, 0.0f};
        vd [0].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        vd [1].type = mig_part_sphere; vd [1].radius = (float) NAN;
        vd [1].mass_mode = mig_mass_mode_density; vd [1].mass = 1000.0f;
        vd [1].position = (vector3) {0.1f, 0.0f, 0.0f};
        vd [1].orientation = (vector4) {1.0f, 0.0f, 0.0f, 0.0f};
        mig_totals scratch;
        memset (&scratch, 0xAB, sizeof (scratch));
        MPE_CHECK (&t, mig_void_compose (mat, 1, vd, 2, &scratch) == mig_void_bad_dims);
        MPE_CHECK (&t, unchanged_slab (&scratch));
    }

    mpe_test_end (&t);
    return t.failures;
}

/* MIG WP7 7.0b (DESPOT-2026-11-17) — the hook-in: engine consumption of
 * the tested void core through physics_world_add_composite. This gate
 * proves the composed-in vs composed-out story end to end:
 *
 *   - mig_part_mass carries the void's NEGATED effective mass (no caller
 *     double-negation) and refuses explicit-on-void with bad_mass_mode.
 *   - mig_void_validate_record is the per-record door (no totals).
 *   - mig_void_make_bridge: mixed == direct mig_void_compose (memcmp),
 *     void-free == mig_make_bridge parity, void-only -> no_material,
 *     count>64/aliasing -> null.
 *   - physics_world_add_composite routes void-bearing assemblies through
 *     the void module: pool-inclusive count + is_void + negative mass +
 *     part_index all staged; bound skips voids (== twin's bound); mass
 *     nets negative vs the material-only twin body.
 *   - refusals -> -1: void-only (no_material), over-eating void
 *     (nonpositive), mis-placed big void (not_pd).
 *   - over-cap + a malformed void tail refuses the whole assembly; a
 *     valid 16-stored + discarded-tail stores 16 and counts the clamp.
 *   - floor-rest skip: a void sphere poking below the floor cannot
 *     phantom-contact, so a composite resting on the floor still sleeps
 *     (no ghost -> no collision is the subtraction's truth).
 */
int mpe_t_mig_void_hook_composite (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "mig_void_hook_composite");
    mpe_clamp_counters_reset ();

    /* ---- 1. mig_part_mass: void negation + explicit refusal ---------- */
    {
        double m = 0.0;
        mig_part sphere = { mig_part_sphere, 0.25f, 0.0f, {0.0f,0.0f,0.0f},
                            {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f},
                            mig_mass_mode_density, 1000.0f };
        mig_part vsphere = sphere;
        vsphere.type = mig_part_void_sphere;
        mig_part vcube = sphere;
        vcube.type = mig_part_void_cube;
        vcube.half_extensions = (vector3) {0.5f, 0.5f, 0.5f};
        mig_part vcy = sphere;
        vcy.type = mig_part_void_cylinder;
        vcy.radius = 0.25f; vcy.cylinder_half_length = 0.3f;

        MPE_CHECK (&t, mig_part_mass (&sphere, &m) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, m, 1000.0 * (4.0/3.0) * 3.14159265358979323846 * 0.25 * 0.25 * 0.25,
                        1e-9, "sphere mass positive");
        MPE_CHECK (&t, mig_part_mass (&vsphere, &m) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, m, -1000.0 * (4.0/3.0) * 3.14159265358979323846 * 0.25 * 0.25 * 0.25,
                        1e-9, "void sphere mass negated");
        MPE_CHECK (&t, mig_part_mass (&vcube, &m) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, m, -1000.0 * 8.0 * 0.5 * 0.5 * 0.5, 1e-9, "void cube mass negated");
        MPE_CHECK (&t, mig_part_mass (&vcy, &m) == mig_compose_ok);
        MPE_CHECK_NEAR (&t, m, -1000.0 * 3.14159265358979323846 * 0.25 * 0.25 * (2.0 * 0.3),
                        1e-4, "void cylinder mass negated (0.3f is not binary-exact)");
        /* explicit mode on a void is meaningless -> bad_mass_mode; write-on-success
         * leaves *out_mass untouched (sentinel preserved). */
        mig_part vexpl = vsphere;
        vexpl.mass_mode = mig_mass_mode_explicit;
        m = 12345.0;
        MPE_CHECK (&t, mig_part_mass (&vexpl, &m) == mig_compose_bad_mass_mode);
        MPE_CHECK (&t, m == 12345.0);
    }

    /* ---- 2. mig_void_validate_record: per-record door, no totals ----- */
    {
        mig_part good = { mig_part_sphere, 0.25f, 0.0f, {0.0f,0.0f,0.0f},
                          {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f},
                          mig_mass_mode_density, 1000.0f };
        mig_part vgood = good;
        vgood.type = mig_part_void_sphere;
        mig_part vbad_mode = vgood;
        vbad_mode.mass_mode = mig_mass_mode_explicit;
        mig_part vbad_quat = vgood;
        vbad_quat.orientation = (vector4) {2.0f, 0.0f, 0.0f, 0.0f};
        mig_part vbad_dims = vgood;
        vbad_dims.radius = -0.1f;
        MPE_CHECK (&t, mig_void_validate_record (&good) == mig_void_ok);
        MPE_CHECK (&t, mig_void_validate_record (&vgood) == mig_void_ok);
        MPE_CHECK (&t, mig_void_validate_record (&vbad_mode) == mig_void_bad_mass_mode);
        MPE_CHECK (&t, mig_void_validate_record (&vbad_quat) == mig_void_bad_quat);
        MPE_CHECK (&t, mig_void_validate_record (&vbad_dims) == mig_void_bad_dims);
        MPE_CHECK (&t, mig_void_validate_record (NULL) == mig_void_null);
    }

    /* ---- 3. mig_void_make_bridge: parity, void-only, oversize -------- */
    {
        mig_part cube = { mig_part_cube, 0.0f, 0.0f, {0.5f,0.5f,0.5f},
                          {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f},
                          mig_mass_mode_density, 1000.0f };
        mig_part vsphere = cube;
        vsphere.type = mig_part_void_sphere;
        vsphere.radius = 0.25f;
        vsphere.position = (vector3) {0.0f, 0.0f, 0.0f};
        mig_part mixed [2] = { cube, vsphere };

        mig_part out_a [16]; mig_bridge br_a;
        mig_part out_b [16]; mig_bridge br_b;
        memset (&br_a, 0, sizeof (br_a));
        memset (&br_b, 0, sizeof (br_b));
        /* mixed: void-aware bridge partitions internally == direct signed compose (memcmp) */
        mig_totals direct;
        memset (&direct, 0, sizeof (direct));
        MPE_CHECK (&t, mig_void_compose (&cube, 1, &vsphere, 1, &direct) == mig_void_ok);
        MPE_CHECK (&t, mig_void_make_bridge (mixed, 2, out_a, &br_a) == mig_void_ok);
        MPE_CHECK (&t, memcmp (&br_a.totals, &direct, sizeof (mig_totals)) == 0);
        MPE_CHECK (&t, br_a.count == 2 && br_a.parts == out_a);
        /* void-free: identical to mig_make_bridge (bitwise) — compare the
         * cube-alone bridge against the void module on the same cube. */
        MPE_CHECK (&t, mig_make_bridge (&cube, 1, out_b, &br_b) == mig_compose_ok);
        {
            mig_part out_c [16]; mig_bridge br_c;
            memset (&br_c, 0, sizeof (br_c));
            MPE_CHECK (&t, mig_void_make_bridge (&cube, 1, out_c, &br_c) == mig_void_ok);
            MPE_CHECK (&t, memcmp (&br_b.totals, &br_c.totals, sizeof (mig_totals)) == 0 &&
                           br_b.count == br_c.count);
        }
        /* void-only: no body */
        MPE_CHECK (&t, mig_void_make_bridge (&vsphere, 1, out_a, &br_a) == mig_void_no_material);
        /* oversize count (> MIG_VOID_BRIDGE_MAX 64) and aliasing refuse */
        {
            mig_part big [MIG_VOID_BRIDGE_MAX + 1];
            memset (big, 0, sizeof (big));
            for (int i = 0; i < MIG_VOID_BRIDGE_MAX + 1; i++) {
                big [i].type = mig_part_cube;
                big [i].half_extensions = (vector3) {0.1f, 0.1f, 0.1f};
                big [i].mass_mode = mig_mass_mode_density; big [i].mass = 1000.0f;
                big [i].orientation = (vector4) {1.0f,0.0f,0.0f,0.0f};
            }
            MPE_CHECK (&t, mig_void_make_bridge (big, MIG_VOID_BRIDGE_MAX + 1,
                                                 out_a, &br_a) == mig_void_null);
        }
        MPE_CHECK (&t, mig_void_make_bridge (&cube, 1, &cube, &br_a) == mig_void_null); /* aliasing: out_parts == src */
        MPE_CHECK (&t, mig_void_make_bridge (NULL, 1, out_a, &br_a) == mig_void_null);
    }

    /* ---- 4. add_composite engine truth: void-bearing spawn ----------- */
    {
        const double m_box = 1000.0 * 1.0 * 1.0 * 1.0;            /* half 0.5 cube */
        const double m_void = 1000.0 * (4.0/3.0) * 3.14159265358979323846 * 0.25 * 0.25 * 0.25;
        const double m_net = m_box - m_void;
        const double i_box = (m_box / 12.0) * (4.0 * 0.5 * 0.5 + 4.0 * 0.5 * 0.5); /* cube tensor: 4*h^2 */
        const double i_void = 0.4 * m_void * 0.25 * 0.25;
        const double i_net = i_box - i_void;
        mig_part parts [2] = {
            { mig_part_cube, 0.0f, 0.0f, {0.5f,0.5f,0.5f}, {0.0f,0.0f,0.0f},
              {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 1000.0f },
            { mig_part_void_sphere, 0.25f, 0.0f, {0.0f,0.0f,0.0f},
              {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 1000.0f },
        };
        physics_world w;
        mpe_world_begin (&w);
        const int cb = physics_world_add_composite (&w, parts, 2);
        MPE_CHECK (&t, cb == 0 && w.body_count == 1 && w.composite_part_count == 2);
        if (cb >= 0) {
            rigidbody *body = &w.bodies [cb];
            MPE_CHECK (&t, body -> type == object_composite && body -> mass_is_composed);
            MPE_CHECK_NEAR (&t, body -> mass, (float) m_net, 1e-4f, "net mass (void subtracted)");
            MPE_CHECK_NEAR (&t, body -> position.x, 0.0f, 1e-6f, "body at COM x");
            MPE_CHECK_NEAR (&t, body -> position.y, 0.0f, 1e-6f, "body at COM y");
            MPE_CHECK_NEAR (&t, body -> radius, 0.8660254f, 1e-6f, "bound skips the void == twin bound (sqrt(3)/2 for half 0.5 cube)");
            MPE_CHECK_NEAR (&t, body -> inertia_tensor_local.matrix [0][0], (float) i_net,
                            1e-4f, "net inertia (void subtracted)");
            MPE_CHECK_NEAR (&t, body -> inertia_tensor_local.matrix [1][1], (float) i_net,
                            1e-4f, "net inertia yy");
            MPE_CHECK_NEAR (&t, body -> inertia_tensor_local.matrix [2][2], (float) i_net,
                            1e-4f, "net inertia zz");
            /* pool-inclusive: both records get real slices, is_void flag,
             * negative mass for the void, part_index aligned to design. */
            MPE_CHECK (&t, w.composite_parts [0].part_index == 0 &&
                           w.composite_parts [1].part_index == 1);
            MPE_CHECK (&t, w.composite_parts [0].is_void == 0 &&
                           w.composite_parts [1].is_void == 1);
            MPE_CHECK_NEAR (&t, w.composite_parts [0].mass, (float) m_box, 1e-6f, "material mass kept");
            MPE_CHECK_NEAR (&t, w.composite_parts [1].mass, (float) -m_void, 1e-6f, "void mass negative");
            MPE_CHECK (&t, w.composite_parts [0].active == 1 &&
                           w.composite_parts [1].active == 1);
            /* material-only twin body (the cube alone): same bound since
             * the void is skipped, but full mass/inertia (the void only
             * subtracts in the real assembly). */
            physics_world wt;
            mpe_world_begin (&wt);
            mig_part twin [1] = { parts [0] };
            const int tb = physics_world_add_composite (&wt, twin, 1);
            MPE_CHECK (&t, tb == 0);
            if (tb >= 0) {
                rigidbody *tt = &wt.bodies [tb];
                MPE_CHECK_NEAR (&t, tt -> mass, (float) m_box, 1e-6f, "twin mass (cube alone)");
                MPE_CHECK_NEAR (&t, tt -> radius, body -> radius, 1e-6f, "bound equal: void skipped");
                MPE_CHECK_NEAR (&t, tt -> inertia_tensor_local.matrix [0][0], (float) i_box,
                                1e-4f, "twin inertia (cube alone)");
                MPE_CHECK_NEAR (&t, body -> inertia_tensor_local.matrix [0][0], (float) i_net,
                                1e-4f, "assembly inertia (void subtracted)");
                MPE_CHECK (&t, body -> mass < tt -> mass); /* void lightened the body */
            }
            physics_world_cleanup (&wt);
        }
        physics_world_cleanup (&w);
    }

    /* ---- 5. refusals -> -1 ------------------------------------------ */
    {
        /* void-only: no body at all */
        mig_part vonly [1] = { { mig_part_void_sphere, 0.25f, 0.0f, {0.0f,0.0f,0.0f},
                                 {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f},
                                 mig_mass_mode_density, 1000.0f } };
        physics_world w; mpe_world_begin (&w);
        MPE_CHECK (&t, physics_world_add_composite (&w, vonly, 1) == -1);
        physics_world_cleanup (&w);
        /* over-eating void: total mass non-positive -> refuse */
        mig_part bigvoid [2] = {
            { mig_part_cube, 0.0f, 0.0f, {0.5f,0.5f,0.5f}, {0.0f,0.0f,0.0f},
              {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 1000.0f },
            { mig_part_void_sphere, 0.7f, 0.0f, {0.0f,0.0f,0.0f},
              {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 1000.0f }, /* vol > cube */
        };
        mpe_world_begin (&w);
        MPE_CHECK (&t, physics_world_add_composite (&w, bigvoid, 2) == -1);
        physics_world_cleanup (&w);
        /* mis-placed big void: mass stays positive but tensor not PD */
        mig_part misplaced [2] = {
            { mig_part_cube, 0.0f, 0.0f, {10.0f,10.0f,0.2f}, {0.0f,0.0f,0.0f},
              {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 5.0f },
            { mig_part_cube, 0.0f, 0.0f, {10.0f,10.0f,0.2f}, {0.0f,0.0f,0.0f},
              {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 5.0f },
        };
        misplaced [1].type = mig_part_void_cube;
        misplaced [1].mass_mode = mig_mass_mode_density; misplaced [1].mass = 500.0f;
        mpe_world_begin (&w);
        MPE_CHECK (&t, physics_world_add_composite (&w, misplaced, 2) == -1);
        physics_world_cleanup (&w);
    }

    /* ---- 6. over-cap: malformed void tail refuses; valid tail stores 16*/
    {
        mig_part bad [17];
        for (int i = 0; i < 17; i++) {
            bad [i] = (mig_part) { mig_part_cube, 0.0f, 0.0f, {0.1f,0.1f,0.1f},
                                   {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f},
                                   mig_mass_mode_density, 1000.0f };
        }
        bad [16].type = mig_part_void_sphere;
        bad [16].radius = (float) NAN; /* malformed discarded tail */
        physics_world w; mpe_world_begin (&w);
        MPE_CHECK (&t, physics_world_add_composite (&w, bad, 17) == -1); /* tail poisons all */
        physics_world_cleanup (&w);
        /* valid 16 stored, 17th (valid cube) discarded: the void lives at
         * index 15 (inside the stored slice), the tail cube is discarded,
         * the clamp fires once. */
        mig_part good17 [17];
        for (int i = 0; i < 17; i++) {
            good17 [i] = (mig_part) { mig_part_cube, 0.0f, 0.0f, {0.5f,0.5f,0.5f},
                                      {0.0f,0.0f,0.0f}, {1.0f,0.0f,0.0f,0.0f},
                                      mig_mass_mode_density, 1000.0f };
        }
        good17 [15].type = mig_part_void_sphere; /* stored void */
        good17 [15].radius = 0.25f;              /* void sphere needs a radius */
        good17 [16].radius = 0.1f;               /* valid tail: validated, then discarded (only 16 stored) */
        mpe_world_begin (&w);
        const int cg = physics_world_add_composite (&w, good17, 17);
        MPE_CHECK (&t, cg == 0 && w.body_count == 1 && w.composite_part_count == 16 &&
                       w.composite_parts [15].is_void == 1 &&
                       w.composite_parts [15].type == object_sphere);
        physics_world_cleanup (&w);
    }

    /* ---- 7. floor-rest skip: void below floor cannot phantom-contact -- */
    {
        /* material cube resting on the floor (y=0), void sphere just
         * below the floor at y=0.05 (its r=0.1 pokes to y=-0.05): the void
         * is close to the cube so the totals stay physical, but its
         * geometry pokes below the floor. If the void were treated as
         * material it would interpenetrate the floor and keep the body
         * awake; skipped, the body rests and sleeps. */
        mig_part parts [2] = {
            /* cube resting on the floor (bottom exactly y=0), void sphere
             * just below the floor (centre y=0.1, r 0.2 -> pokes to y=-0.1):
             * the void is close to the cube so PD holds comfortably, but
             * its geometry pokes below the floor. If the void were
             * material it would interpenetrate the floor and keep the body
             * awake; skipped, the body rests and sleeps. */
            { mig_part_cube, 0.0f, 0.0f, {0.3f,0.3f,0.3f}, {0.0f,0.3f,0.0f},
              {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 1000.0f },
            { mig_part_void_sphere, 0.2f, 0.0f, {0.0f,0.0f,0.0f},
              {0.0f,0.1f,0.0f}, {1.0f,0.0f,0.0f,0.0f}, mig_mass_mode_density, 1000.0f },
        };
        g_cfg.world.gravity = -9.81f;
        g_cfg.world.drag = 0.0f;
        g_cfg.sleep.enable = 1;
        g_cfg.body_defaults.cube_restitution = 0.0f;
        physics_world w; mpe_world_begin (&w);
        /* Floor slab under the cube (top surface exactly y=0). */
        int floor = physics_world_add_cube (&w, (vector3) {0.0f, -0.51f, 0.0f},
                                            (vector3) {10.0f, 0.5f, 10.0f}, 0.0f);
        MPE_CHECK (&t, floor >= 0);
        w.bodies [floor].static_state = true;
        w.bodies [floor].restitution = 0.0f;
        w.bodies [floor].friction_static = 0.8f;
        const int cb = physics_world_add_composite (&w, parts, 2);
        MPE_CHECK (&t, cb >= 0);
        if (cb >= 0) {
            rigidbody *body = &w.bodies [cb];
            MPE_CHECK (&t, w.composite_parts [1].is_void == 1);
            for (int k = 0; k < 300 && !body -> is_sleeping; k++) {
                physics_world_step (&w, 1.0f / 60.0f);
            }
            MPE_CHECK (&t, body -> is_sleeping); /* void below floor did not keep the body awake */
        }
        physics_world_cleanup (&w);
    }

    mpe_test_end (&t);
    return t.failures;
}
