/* physics_world_modules.c — live-world registry and module
 * attach/detach lifecycle.
 *
 * Extracted 2026-12-21 from physics_world.c (god-file split slice 3):
 * the live-world registry block and the module attach/detach block
 * (formerly lines 42-142 and 552-776 of physics_world.c) moved
 * verbatim; cross-TU entries are declared in
 * physics_world_internal.h. Behavior is pinned by the full suite
 * (module lifecycle gates + loader/registry tests). */
#include "physics_world.h"
#include "physics_world_internal.h" /* parallel-TU + step-resolve interface (slice 2) */
#include "mpe_registry.h"
#include "mpe_loader.h"
#include "mpe_diag.h"
#include "mpe_platform.h"
#include "../physics/collision_mechanics.h"
#include "../physics/broadphase.h"
#include "../physics/constraint.h" /* MPE_FTC_067 */
#include "../physics/islands.h"
#include "../physics/depenetration.h"
#include "../scene/boundary.h"
#include "det_math.h" /* bit-identical damping factors on all IEEE targets */
#include "simd_math.h" /* DESPOT-2026-10-08 SIMD fast path (SSE2, scalar fallback) */
#include <pthread.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h> /* 2.6.5: sqrt/fabs/fmax on the hull spawn path */
#include <float.h> /* 2.6.5: FLT_MAX in the hull-hull support scan */

/* Live-world registry: init registers, cleanup removes. Loader and
 * registry-unregister paths iterate it to detach/reset every world that
 * references dying code BEFORE dlclose or slot reuse. Fixed cap of 64
 * live worlds (headless tests + GUI + TUI stay far below; overflow
 * refuses init-time registration but stepping still works — the world
 * just can't be auto-purged, documented in the header). */
static physics_world *s_live_worlds [MPE_MAX_LIVE_WORLDS];
static int s_live_count = 0;
static pthread_mutex_t s_live_lock = PTHREAD_MUTEX_INITIALIZER;
void live_world_add (physics_world *world) {
    pthread_mutex_lock (&s_live_lock);
    for (int i = 0; i < s_live_count; i++) {
        if (s_live_worlds [i] == world) {
            pthread_mutex_unlock (&s_live_lock);
            return;
        }
    }
    if (s_live_count < MPE_MAX_LIVE_WORLDS)
        s_live_worlds [s_live_count++] = world;
    else {
        /* DESPOT-2026-10-07 P1-2: overflow used to silently skip registration
         * while stepping continued — the world became invisible to
         * auto-purge and unload required manual detach. Loud now. */
        fprintf (stderr, "[mpe] LIVE-WORLD cap %d reached; world %p steps but is invisible to auto-purge (detach manually before unload)\n",
                 MPE_MAX_LIVE_WORLDS, (const void *) world);
        fflush (stderr);
    } pthread_mutex_unlock (&s_live_lock);
} /* `physics_world` is commonly a stack object whose bytes are indeterminate
 * before its first init. Detect re-init by address in the registry instead
 * of probing fields in that uninitialized object. */
bool live_world_contains (const physics_world *world) {
    bool found = false;
    pthread_mutex_lock (&s_live_lock);
    for (int i = 0; i < s_live_count; i++) {
        if (s_live_worlds [i] == world) {
            found = true;
            break;
        }
    } pthread_mutex_unlock (&s_live_lock);
    return found;
}
void live_world_remove (physics_world *world) {
    pthread_mutex_lock (&s_live_lock);
    for (int i = 0; i < s_live_count; i++) {
        if (s_live_worlds [i] == world) {
            for (int j = i; j + 1 < s_live_count; j++)
                s_live_worlds [j] = s_live_worlds [j + 1];
            s_live_count--;
            break;
        }
    } pthread_mutex_unlock (&s_live_lock);
}
int physics_world_live_list (physics_world **out, int cap) {
    if (!out || cap <= 0)
        return 0;
    pthread_mutex_lock (&s_live_lock);
    int n = (s_live_count < cap) ? s_live_count : cap;
    for (int i = 0; i < n; i++)
        out [i] = s_live_worlds [i];
    int total = s_live_count;
    pthread_mutex_unlock (&s_live_lock);
    (void) total;
    return n;
} /* Reset stage slots aliasing dead registry entries (called by registry
 * unregister paths while the old code is still mapped). Foreign stage
 * state is owned by the module (header: never freed by the world), so the
 * module's stage_detach hook runs first (resolved by code address — stage
 * slots keep the iface, not the desc), then the pointers are dropped. */
void physics_world_forget_stage_pointers (const mpe_broadphase_if_t *bi, const mpe_solver_if_t *si) {
    physics_world *ws [MPE_MAX_LIVE_WORLDS];
    int n = physics_world_live_list (ws, MPE_MAX_LIVE_WORLDS);
    for (int i = 0; i < n; i++) {
        if (bi && ws [i] -> broadphase_if == bi) {
            if (bi -> generate)
                mpe_loader_call_stage_detach_for_fn ((const void *) bi -> generate, ws [i]);
            ws [i] -> broadphase_if = NULL;
            ws [i] -> broadphase_state = NULL;
        }
        if (si && ws [i] -> solver_if == si) {
            if (si -> resolve)
                mpe_loader_call_stage_detach_for_fn ((const void *) si -> resolve, ws [i]);
            else if (si -> poisson)
                mpe_loader_call_stage_detach_for_fn ((const void *) si -> poisson, ws [i]);
            else if (si -> rolling)
                mpe_loader_call_stage_detach_for_fn ((const void *) si -> rolling, ws [i]);
            else if (si -> split)
                mpe_loader_call_stage_detach_for_fn ((const void *) si -> split, ws [i]);
            ws [i] -> solver_if = NULL;
            ws [i] -> solver_state = NULL;
        }
    }
} /* Detach a named tick module from every live world (registry unregister
 * path). Detach hooks run while the .so is still mapped. */
void physics_world_detach_module_everywhere (const char *name) {
    if (!name)
        return;
    physics_world *ws [MPE_MAX_LIVE_WORLDS];
    int n = physics_world_live_list (ws, MPE_MAX_LIVE_WORLDS);
    for (int i = 0; i < n; i++)
        physics_world_detach_module (ws [i], name);
}

/* DESPOT-2026-09-29: re-resolve a snapshotted module's live state.
 *
 * physics_world_step snapshots {desc, state} and then invokes each hook,
 * which the header and readme both describe as safe ("a hook may
 * attach/detach (structural change deferred in effect to next tick)").
 * Deferring the TABLE change is not enough: physics_world_detach_module runs
 * desc->detach(), which FREES mod_state (ftc_fleet_detach -> ftc_fleet_destroy
 * -> free). The snapshot then reached that slot and called
 * mods[mi]->pre_step(world, dt, states[mi]) with a dangling state pointer.
 * The dlclose variant is worse: a hook that also calls mpe_loader_unload on a
 * sibling unmaps the image, and the loop reads the function pointer straight
 * out of unmapped memory.
 *
 * Fix: never call through the snapshotted state. Look the descriptor up in
 * the LIVE table each time and skip it if it is no longer attached. Modules
 * attached mid-tick are correctly deferred to the next tick (matching the
 * documented contract), and modules detached mid-tick are never invoked. */
bool physics_world_module_live_state (physics_world *world, const mpe_module_desc_t *desc, void **out_state) {
    if (out_state)
        * out_state = NULL;
    if (!world || !desc)
        return false;
    int n = world -> tick_module_count;
    if (n > 16)
        n = 16;
    for (int i = 0; i < n; i++) {
        if (world -> tick_modules [i] == desc) {
            if (out_state)
                * out_state = world -> tick_module_state [i];
            return true;
        }
    } return false;
}
const char *physics_world_attach_strerror (int code) {
    switch (code) {
        case 0: return ("ok");
        case MPE_ATTACH_E_NULL: return ("null world or module descriptor");
        case MPE_ATTACH_E_ABI: return ("module ABI does not match the engine (rebuild the plugin against this tree)");
        case MPE_ATTACH_E_COUNT: return ("world tick-module count is corrupt (cleanup reset it; re-init the world)");
        case MPE_ATTACH_E_TABLE: return ("module table full (detach another module first)");
        case MPE_ATTACH_E_HOOK: return ("the module's own attach hook refused (see its message above)");
        case MPE_ATTACH_E_NAME: return ("module has no name");
        default: return ("unknown attach failure");
    }
}
int physics_world_attach_module (physics_world *world, const mpe_module_desc_t *desc) {
    /* Every rejection is a DISTINCT negative code and a diag record. These
     * used to collapse into a bare -1, which forced the UI to print a guess
     * ("table full / attach hook") that was wrong more often than right.
     * All codes stay < 0 so every existing `>= 0` / `< 0` caller is
     * unaffected — only the ability to name the cause is new. */
    if (!world || !desc) {
        MPE_DIAG_ERROR ("attach", "E_NULL", "attach rejected: %s (world=%p desc=%p)", world ? "descriptor is NULL" : "world is NULL",
                        (const void *) world, (const void *) desc);
        return MPE_ATTACH_E_NULL;
    }
    if (desc->abi < MPE_MODULE_ABI_MIN || desc->abi > MPE_MODULE_ABI) {
        MPE_DIAG_ERROR ("attach", "E_ABI", "attach rejected: '%s' has ABI %u, engine accepts %u..%u",
                        desc->name ? desc->name : "(unnamed)", desc->abi,
                        (unsigned) MPE_MODULE_ABI_MIN, (unsigned) MPE_MODULE_ABI);
        return MPE_ATTACH_E_ABI;
    }
    /* DESPOT-2026-10-12 P1: validate count BEFORE any indexed read. A
     * never-init'ed stack world holds an indeterminate count; the old order
     * iterated tick_modules[] first (OOB read + NULL-deref in the E_TABLE
     * listing path). Corrupt count is refused before it is used as a bound. */
    if (world->tick_module_count < 0 || world->tick_module_count > MPE_MAX_TICK_MODULES) {
        MPE_DIAG_ERROR ("attach", "E_COUNT", "attach rejected: tick_module_count=%d outside [0,%d] for '%s'",
                        world->tick_module_count, MPE_MAX_TICK_MODULES, desc->name ? desc->name : "(unnamed)");
        return MPE_ATTACH_E_COUNT;
    }
    for (int i = 0; i < world->tick_module_count; i++)
        if (world->tick_modules [i] == desc)
            return i;
    if (world->tick_module_count >= MPE_MAX_TICK_MODULES) {
        MPE_DIAG_ERROR ("attach", "E_TABLE", "attach rejected: table full (%d/%d slots in use); attached: ", world->tick_module_count,
                        MPE_MAX_TICK_MODULES);
        for (int i = 0; i < world->tick_module_count; i++) {
            MPE_DIAG_INFO ("attach", "E_TABLE_LIST", "  slot %d: '%s'", i,
                           world->tick_modules [i] && world->tick_modules [i]->name ? world->tick_modules [i]->name : "?");
        }
        return MPE_ATTACH_E_TABLE;
    }
    if (!desc->name || !*desc->name) {
        /* Only the null case is a guard: a missing name makes every later
         * strcmp and the registry's owned 64-byte copy undefined. Length is
         * NOT enforced here — the registry already truncates safely, and
         * adding a second, different limit is how a valid module would end
         * up rejected for no stated reason. */
        MPE_DIAG_ERROR ("attach", "E_NAME", "attach rejected: module name is missing");
        return MPE_ATTACH_E_NAME;
    }
void *st = NULL;
if (desc->attach) {
        /* Call the hook EXACTLY once: it owns side effects (spawning a
         * child process, allocating pools). Capturing the code once and
         * reporting that value is the whole point — the module knows why
         * it refused, and guessing on its behalf is what cost days. */
        int hook_rc = desc->attach (world, &st);
        if (hook_rc != 0) {
            MPE_DIAG_ERROR ("attach", "E_HOOK", "attach rejected: '%s' attach hook returned %d (state=%p)", desc->name, hook_rc, st);
            return MPE_ATTACH_E_HOOK;
        }
    }
    world -> tick_modules [world -> tick_module_count] = desc;
    world -> tick_module_state [world -> tick_module_count] = st;
    mpe_loader_retain_module (desc);
    return world -> tick_module_count++;
}
int physics_world_detach_module (physics_world *world, const char *name) {
    if (!world || !name) {
        MPE_DIAG_ERROR ("detach", "E_NULL", "detach rejected: %s", world ? "name is NULL" : "world is NULL");
        return MPE_DETACH_E_NULL;
    }
    /* DESPOT-2026-10-12 P1: same corrupt-count guard as attach. Detach had
     * no clamp at all; a garbage count drove OOB reads in both the search
     * loop and the not-found listing loop below. */
    if (world->tick_module_count < 0 || world->tick_module_count > MPE_MAX_TICK_MODULES) {
        MPE_DIAG_ERROR ("detach", "E_COUNT", "detach rejected: tick_module_count=%d outside [0,%d] for '%s'",
                        world->tick_module_count, MPE_MAX_TICK_MODULES, name);
        return MPE_DETACH_E_COUNT;
    }
    for (int i = 0; i < world->tick_module_count; i++) {
        if (world -> tick_modules [i] && world -> tick_modules [i] -> name &&
            strcmp (world -> tick_modules [i] -> name, name) == 0) {
            if (world -> tick_modules [i] -> detach)
                world -> tick_modules [i] -> detach (world, world -> tick_module_state [i]);
            mpe_loader_release_module (world -> tick_modules [i]);
            for (int j = i; j + 1 < world -> tick_module_count; j++) {
                world -> tick_modules [j] = world -> tick_modules [j + 1];
                world -> tick_module_state [j] = world -> tick_module_state [j + 1];
            } world -> tick_module_count--;
            world -> tick_modules [world -> tick_module_count] = NULL;
            world -> tick_module_state [world -> tick_module_count] = NULL;
            MPE_DIAG_INFO ("detach", "OK", "detached '%s' from slot %d (%d remaining)", name, i, world->tick_module_count);
            return 0;
        }
    }
    /* Name the real situation: not attached, vs attached under a DIFFERENT
     * name (usually a wrong argument or a name collision). */
    MPE_DIAG_ERROR ("detach", "E_NOTFOUND", "detach rejected: no module named '%s' is attached; attached now: ", name);
    if (world->tick_module_count == 0) {
        MPE_DIAG_INFO ("detach", "E_NOTFOUND_LIST", "  (none — the world has zero attached modules)");
    }
    for (int i = 0; i < world->tick_module_count; i++)
        MPE_DIAG_INFO ("detach", "E_NOTFOUND_LIST", "  slot %d: '%s'", i,
                       world->tick_modules [i] && world->tick_modules [i] -> name ? world->tick_modules [i] -> name : "?");
    return MPE_DETACH_E_NOTFOUND;
} /* Registry-first shape dispatch with built-in fallback.
 * Handles swapped (cube,sphere)/(cyl,sphere)/(cyl,cube) by trying the
 * registered orientation first, then the swapped orientation with a
 * normal flip — mirroring the legacy inline chains. Custom shapes
 * go through the registry only (no built-in fallback). */
/* Sanitise a manifold a FOREIGN pair handler just wrote.
 *
 * DESPOT-2026-09-29: `collision_data` is handed to plugin pair handlers by
 * pointer, and nothing validated what they wrote back. contacts[] is a fixed
 * 4-element array, but the handler chooses contact_count, so returning
 * count = 64 made collision_prepare_solver write 60 contact_point_data
 * structs past the end of the manifold slot -- corrupting neighbouring
 * manifolds and then the heap. A handler returning object_a = NULL NULL-derefs
 * two lines into the solver (the guard only covered the cache id).
 *
 * mpe_module.h documents the struct as NOT a frozen ABI, so a plugin is
 * exactly as likely to get this wrong as to get it right. Clamp here, at the
 * single choke point every plugin path passes through, and refuse a manifold
 * whose bodies are not the pair we asked about.
 */
bool a3_sanitize_plugin_manifold (collision_data *out, const rigidbody *a, const rigidbody *b) {
    if (!out)
        return false;
    if (out -> contact_count < 0 || out -> contact_count > MPE_MAX_MANIFOLD_CONTACTS) { out -> contact_count = MPE_MAX_MANIFOLD_CONTACTS; }
    /* The pipeline is dispatching the pair (a,b); that is what the solver
     * must act on, so the dispatcher asserts it rather than trusting the
     * handler. A handler that leaves these NULL would NULL-deref two lines
     * into collision_prepare_solver; one that points them at other bodies
     * would have the solver apply impulses to unrelated objects. Both are
     * removed by overwriting, which also keeps a sloppy-but-harmless handler
     * (tests/module_test.c sets object_b = a) working. */
    out -> object_a = (rigidbody *) a;
    out -> object_b = (rigidbody *) b;
    if (out -> contact_count > 0) {
        float n2 = vector3_length_squared (out -> normal_vector);
        if (!isfinite (n2) || !(n2 > 1e-12f)) {
            out -> contact_count = 0;
            return false;
        }
        /* DESPOT-2026-10-07 P1-1: a buggy/hostile mpe_collide_fn could return
         * penetration=NaN, position=1e30 and the solver would ingest it into
         * velocities of two bodies per tick. Validate every contact field
         * at this choke point; zero-count the manifold on violation. */
        for (int i = 0; i < out -> contact_count; i++) {
            contact_point_data *cp = &out -> contacts [i];
            if (!isfinite (cp -> penetration) || (cp -> penetration < -10.0f) || (cp -> penetration > 10.0f)) {
                out -> contact_count = 0;
                return false;
            }
            if (!isfinite (cp -> position.x) || !isfinite (cp -> position.y) || !isfinite (cp -> position.z)) {
                out -> contact_count = 0;
                return false;
            }
            if ((cp -> position.x < -500.0f) || (cp -> position.x > 500.0f) || (cp -> position.y < -500.0f) ||
                (cp -> position.y > 1000.0f) || (cp -> position.z < -500.0f) || (cp -> position.z > 500.0f)) {
                out -> contact_count = 0;
                return false;
            }
            if (!isfinite (cp -> local_position_a.x) || !isfinite (cp -> local_position_a.y) ||
                !isfinite (cp -> local_position_a.z) || !isfinite (cp -> local_position_b.x) ||
                !isfinite (cp -> local_position_b.y) || !isfinite (cp -> local_position_b.z)) {
                out -> contact_count = 0;
                return false;
            }
            if (!isfinite (cp -> ra.x) || !isfinite (cp -> ra.y) || !isfinite (cp -> ra.z) || !isfinite (cp -> rb.x) ||
                !isfinite (cp -> rb.y) || !isfinite (cp -> rb.z)) {
                out -> contact_count = 0;
                return false;
            }
            if (!isfinite (cp -> tangent_vector.x) || !isfinite (cp -> tangent_vector.y) ||
                !isfinite (cp -> tangent_vector.z)) {
                out -> contact_count = 0;
                return false;
            }
        }
    } return true;
}
