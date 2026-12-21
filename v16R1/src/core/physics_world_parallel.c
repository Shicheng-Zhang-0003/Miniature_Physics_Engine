/* physics_world_parallel.c — persistent deterministic thread pool and
 * the parallel step ranges (sanitize, island solve, integrate, CCD,
 * narrowphase).
 *
 * Extracted 2026-12-21 from physics_world.c (god-file split slice 2,
 * same pattern as physics_world_hull.c): the pool + parallel-range
 * block (formerly lines 29-766 of physics_world.c) moved verbatim;
 * cross-TU entries are declared in physics_world_internal.h.
 * Behavior is pinned by the full suite incl. thread-count regimes
 * (quick profile runs 5 regimes; determinism hash gates). */
#include "physics_world.h"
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
#include <string.h> /* opt-in pool/buckling policy env parsing */
#include "physics_world_internal.h"
/* =====================================================================
 * PERSISTENT DETERMINISTIC THREAD POOL
 *
 * Threads are created ONCE (lazily, on first parallel call when
 * MPE_THREADS > 1) and sleep on a condition variable between ticks.
 * This eliminates the pthread_create/destroy overhead that previously
 * dominated every tick when running with multiple threads.
 *
 * Design rule: every thread writes to a DISJOINT set of bodies. Islands
 * are connected components (no shared bodies between islands), so
 * per-island solve + per-body integration are embarrassingly parallel.
 * Within one island the solve order is unchanged (Gauss-Seidel preserved).
 * Thread scheduling never affects results: disjoint writes + fixed order
 * = bitwise identical to serial, on every thread count.
 * ===================================================================== */
#define MPE_MAX_POOL_THREADS 8
static int s_pool_threads = 0;
static pthread_t s_pool_tids [MPE_MAX_POOL_THREADS];
static pthread_mutex_t s_pool_lock = PTHREAD_MUTEX_INITIALIZER;
/* A pool phase is global, so only one world may publish work to it at a
 * time. Keep this lock across publication and completion; s_pool_lock alone
 * protects each publication but would still let a second stepping thread
 * replace the first world's phase while its workers are running. */
static pthread_mutex_t s_pool_dispatch_lock = PTHREAD_MUTEX_INITIALIZER;
/* PID that created the persistent pool. A forked child inherits pool
 * memory + cond vars but NOT worker threads; dispatching would wait
 * forever. Track ownership so children run serial without touching any
 * inherited locks. */
static int s_pool_owner_pid = 0;
static pthread_cond_t s_pool_work_cond = PTHREAD_COND_INITIALIZER;
static pthread_cond_t s_pool_done_cond = PTHREAD_COND_INITIALIZER;
static volatile int s_pool_tasks_total = 0;
static volatile int s_pool_tasks_done = 0;
/* Opt-in grain policy. Shipped behavior stays one index per claim; setting
 * MPE_POOL_CHUNKED=1 publishes one contiguous chunk per worker instead.
 * Tasks/total always count CHUNKS when chunking is active (never raw items),
 * otherwise workers drain the queue before their chunk executes. */
static int s_pool_chunked = 0;
static int s_pool_chunk_size = 1;
/* _Atomic for the C11-fallback path (MPE_PLATFORM atomic macros);
 * the GNU path treats it identically. */
static MPE_ATOMIC_TYPE(int) s_pool_tasks_remaining = 0;
static volatile int s_pool_shutdown = 0;
typedef void (*mpe_pool_func_t)(void *data, int start, int end);
static mpe_pool_func_t s_pool_func = NULL;
static void *s_pool_data = NULL;
static int s_pool_start = 0;
static int s_pool_end = 0;
static void *s_pool_worker (void *arg) {
    (void) arg;
    for (;;) {
        pthread_mutex_lock (&s_pool_lock);
        /* Wait until there are unclaimed units in the current phase, or
         * shutdown. Workers never exit mid-phase: when all units are
         * claimed they wait for the next broadcast (next mpe_pool_parallel_for
         * call resets done/total and broadcasts). */
        while (s_pool_tasks_done >= s_pool_tasks_total && !s_pool_shutdown) {
            pthread_cond_wait (&s_pool_work_cond, &s_pool_lock);
        }
        if (s_pool_shutdown) {
            pthread_mutex_unlock (&s_pool_lock);
            return NULL;
        }
        /* DESPOT-2026-10-19: claim AND snapshot the phase under the mutex.
         * Before this fix, s_pool_func/data/start/end were plain globals
         * written by the main thread outside the lock and read by workers
         * after unlocking — a worker descheduled between its claim and its
         * read could execute the NEXT phase's function on THIS phase's
         * chunk (UB: torn/mismatched dispatch; observed as a rare >180 s
         * hang of test_paranoia_determinism at MPE_THREADS=4). It also
         * checked `my_idx >= total` after unlocking, racing the reset. */
        int my_idx = s_pool_tasks_done++;
        if (my_idx >= s_pool_tasks_total) {
            /* Cannot normally happen now that claims are lock-serialized
             * against the phase reset; kept strictly safe: we were not
             * counted in `remaining`, so do not decrement it. */
            pthread_mutex_unlock (&s_pool_lock);
            continue;
        }
        mpe_pool_func_t func = s_pool_func;
        void *data = s_pool_data;
        int cs = s_pool_start + my_idx * s_pool_chunk_size;
        int ce = cs + s_pool_chunk_size;
        if (ce > s_pool_end) { ce = s_pool_end; }
        pthread_mutex_unlock (&s_pool_lock);
        if (cs < ce && func) {
            func (data, cs, ce);
        }
        int remaining = MPE_ATOMIC_FETCH_SUB (&s_pool_tasks_remaining, 1, MPE_ATOMIC_ACQ_REL) - 1;
        if (remaining == 0) {
            pthread_mutex_lock (&s_pool_lock);
            pthread_cond_signal (&s_pool_done_cond);
            pthread_mutex_unlock (&s_pool_lock);
        }
    } return NULL;
}
/* Pure grain planner; exported so regressions can pin the exact task count
 * without depending on ambient thread state or actually spawning workers. */
int mpe_pool_chunk_plan (int n, int threads, int chunked, int *chunk_size, int *tasks) {
    if (chunk_size) { *chunk_size = 1; }
    if (tasks) { *tasks = 0; }
    if ((n <= 0) || (threads <= 0)) { return 0; }
    if (threads <= 1) {
        if (chunk_size) { *chunk_size = n; }
        if (tasks) { *tasks = 1; }
        return 1;
    }
    if (chunked) {
        int chunk = (n + threads - 1) / threads;
        if (chunk < 1) { chunk = 1; }
        int nchunks = (n + chunk - 1) / chunk;
        if (chunk_size) { *chunk_size = chunk; }
        if (tasks) { *tasks = nchunks; }
        return 1;
    }
    if (tasks) { *tasks = n; }
    return 1;
}
/* Compare penetration across TICKS (after split correction), never inside
 * velocity sweeps where geometry has not moved. A stalled trace retires the
 * extra sweeps after max_stall attempts; new progress re-arms them. */
int mpe_buckling_guard_should_run (bool policy, bool any_awake, float worst_pen, float slop,
                                   float *last_worst, int *stall_ticks, int max_stall) {
    if (!policy) { return 1; }
    if (!last_worst || !stall_ticks) { return 0; }
    if (max_stall < 1) { max_stall = 1; }
    if (!any_awake || !isfinite (worst_pen) || (worst_pen <= slop)) {
        *last_worst = isfinite (worst_pen) ? worst_pen : 0.0f;
        *stall_ticks = 0;
        return 0;
    }
    float improvement = *last_worst - worst_pen;
    if ((*last_worst <= 0.0f) || (improvement > 1.0e-4f)) {
        *last_worst = worst_pen;
        *stall_ticks = 0;
        return 1;
    }
    (*stall_ticks)++;
    return *stall_ticks < max_stall;
}
static int mpe_thread_count (void) {
    const char *env = getenv ("MPE_THREADS");
    int threads = 1;
    if (env) {
        char *end = NULL;
        long tv = strtol (env, &end, 10);
        if ((end != env) && (*end == '\0') && (tv >= 1) && (tv <= 8)) { threads = (int) tv; }
        else if ((end != env) && (*end == '\0')) { threads = (tv < 1) ? 1 : 8; }
    }
    if (threads < 1) { threads = 1; }
    if (threads > 8) { threads = 8; }
    return threads;
}
static void mpe_pool_init (void) {
    /* Forked children inherit pool memory but not pool workers. Reset
     * serial WITHOUT locking inherited mutexes or joining absent threads. */
    int current_pid = getpid ();
    if (s_pool_threads > 1 && s_pool_owner_pid != current_pid) {
        s_pool_threads = 1;
        s_pool_owner_pid = current_pid;
        s_pool_tasks_total = 0;
        s_pool_tasks_done = 0;
        s_pool_shutdown = 0;
        MPE_ATOMIC_STORE_n (&s_pool_tasks_remaining, 0, MPE_ATOMIC_RELEASE);
        return;
    }
    /* DESPOT-2026-10-19: serialize lazy creation. Two threads stepping two
     * independent worlds could previously both enter here and create two
     * overlapping teams (or double-set s_pool_threads), which desynced the
     * worker wait counters. */
    pthread_mutex_lock (&s_pool_lock);
    if (s_pool_threads > 0) { pthread_mutex_unlock (&s_pool_lock); return; }
    s_pool_owner_pid = getpid ();
    s_pool_threads = mpe_thread_count ();
    {
        const char *chunked = getenv ("MPE_POOL_CHUNKED");
        s_pool_chunked = (chunked && (strcmp (chunked, "1") == 0)) ? 1 : 0;
    }
    if (s_pool_threads <= 1) { pthread_mutex_unlock (&s_pool_lock); return; }
    s_pool_shutdown = 0;
    s_pool_tasks_total = 0;
    s_pool_tasks_done = 0;
    MPE_ATOMIC_STORE_n (&s_pool_tasks_remaining, 0, MPE_ATOMIC_RELEASE);
    for (int t = 0; t < s_pool_threads; t++) {
        if (pthread_create (&s_pool_tids [t], NULL, s_pool_worker, NULL) != 0) {
            s_pool_tids [t] = 0;
            s_pool_threads = t;
            break;
        }
    }
    pthread_mutex_unlock (&s_pool_lock);
}
/* Parallel for-over-range: divides [start, end) into contiguous chunks,
 * one per thread, runs s_pool_func on each chunk, waits for completion.
 * Deterministic: same chunk boundaries every call. */
static void mpe_pool_parallel_for (int start, int end, mpe_pool_func_t func, void *data) {
    int n = end - start;
    if (n <= 0) { return; }
    /* Fork safety: in a forked child the pool's worker threads do not
     * exist. Never lock inherited mutexes / wait on inherited condvars;
     * run inline. This also protects CLI/test harnesses that capture
     * stderr by fork+exec-style children while MPE_THREADS > 1. */
    if (s_pool_threads > 1 && s_pool_owner_pid != getpid ()) {
        s_pool_threads = 1;
        s_pool_owner_pid = getpid ();
        s_pool_tasks_total = 0;
        s_pool_tasks_done = 0;
        MPE_ATOMIC_STORE_n (&s_pool_tasks_remaining, 0, MPE_ATOMIC_RELEASE);
        func (data, start, end);
        return;
    }
    int threads = s_pool_threads;
    if ((threads <= 1)) {
        func (data, start, end);
        return;
    }
    /* This pool has one process-wide phase descriptor. Serialize whole
     * dispatches, including the wait, so concurrent physics_world_step calls
     * cannot publish one world's callback/range over another's active work. */
    pthread_mutex_lock (&s_pool_dispatch_lock);
    /* DESPOT-2026-10-19: publish the whole phase under the mutex. The old
     * code wrote these globals unlocked, so workers could observe a mix of
     * the previous phase's func/range and the new phase's counters. */
    pthread_mutex_lock (&s_pool_lock);
    s_pool_func = func;
    s_pool_data = data;
    s_pool_start = start;
    s_pool_end = end;
    /* Publish chunks, never items: a chunk must be wholly claimed before a
     * worker can execute it, or the completion counter reaches zero early. */
    {
        int chunk = 1;
        int ntasks = n;
        mpe_pool_chunk_plan (n, threads, s_pool_chunked, &chunk, &ntasks);
        s_pool_chunk_size = chunk;
        s_pool_tasks_total = ntasks;
        s_pool_tasks_done = 0;
        MPE_ATOMIC_STORE_n (&s_pool_tasks_remaining, ntasks, MPE_ATOMIC_RELEASE);
    }
    pthread_cond_broadcast (&s_pool_work_cond);
    while (MPE_ATOMIC_LOAD_n (&s_pool_tasks_remaining, MPE_ATOMIC_ACQUIRE) > 0) {
        pthread_cond_wait (&s_pool_done_cond, &s_pool_lock);
    }
    pthread_mutex_unlock (&s_pool_lock);
    pthread_mutex_unlock (&s_pool_dispatch_lock);
}
/* ---- Parallel slice helpers (operate on disjoint body ranges) ---------- */
typedef struct {
    physics_world *world;
    int start;
    int end;
} mpe_slice_t;
static void mpe_sanitize_range (void *data, int start, int end) {
    physics_world *w = (physics_world *) data;
    for (int i = start; i < end; i++) {
        rigidbody_sanitize (&w -> bodies [i]);
    }
}
void mpe_parallel_sanitize (physics_world *world) {
    int n = world -> body_count;
    if (n <= 0) { return; }
    mpe_pool_init ();
    int threads = s_pool_threads;
    if (threads <= 1) {
        for (int i = 0; i < n; i++) {
            rigidbody_sanitize (&world -> bodies [i]);
        } return;
    }
    mpe_pool_parallel_for (0, n, mpe_sanitize_range, world);
}
/* mpe_step_resolve: declared in physics_world_internal.h, defined in
 * physics_world.c (solver stage dispatch). */
/* ---- Parallel island solve -------------------------------------------
 *
 * Each task solves ONE island's manifolds (2 visits each, preserving the
 * manifold sort order) plus that island's active constraints. Writes only
 * to bodies in that island, so threads are disjoint.
 */
/* Run one solver "sweep" across all awake islands in parallel: each island's
 * manifolds are solved by one thread, in sort order. Joined before return
 * so the next serial phase (constraint_solve_all) sees consistent state. */
typedef struct {
    physics_world *world;
    int island_id;
    int *manifold_indices;
    int manifold_count;
    float dt;
    int iter;
    bool friction_only;
    const mpe_config_t *cfg; /* per-tick snapshot; never re-read live g_cfg */
} mpe_island_task_t;
static void mpe_solve_island_range (void *data, int start, int end) {
    mpe_island_task_t *tasks = (mpe_island_task_t *) data;
    for (int i = start; i < end; i++) {
        mpe_island_task_t *t = &tasks [i];
        physics_world *w = t -> world;
        const mpe_config_t *cfg = t -> cfg;
        for (int mi = 0; mi < t -> manifold_count; mi++) {
            int m = t -> manifold_indices [mi];
            if (!w -> manifold_awake [m]) { continue; }
            mpe_step_resolve (w, &w -> manifolds [m], t -> dt, t -> friction_only, t -> iter, cfg);
            mpe_step_resolve (w, &w -> manifolds [m], t -> dt, t -> friction_only, t -> iter + 1, cfg);
        }
    }
}
void mpe_parallel_solve_sweep (physics_world *world, int manifold_count, float dt, int iter,
                                      const mpe_config_t *cfg, bool friction_only) {
    int threads = s_pool_threads;
    int island_total = islands_count (world);
    if ((threads <= 1) || (island_total <= 1) || (manifold_count <= 0)) {
        /* Serial fallback: identical order, identical results. */
        for (int o = 0; o < manifold_count; o++) {
            int m = world -> manifold_order [o];
            if (!world -> manifold_awake [m]) { continue; }
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter, cfg);
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter + 1, cfg);
        } return;
    }
    mpe_pool_init ();
    threads = s_pool_threads;
    if ((threads <= 1) || (island_total <= 1) || (manifold_count <= 0)) {
        for (int o = 0; o < manifold_count; o++) {
            int m = world -> manifold_order [o];
            if (!world -> manifold_awake [m]) { continue; }
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter, cfg);
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter + 1, cfg);
        } return;
    }
    /* Assign each manifold to its island (via body A). Heap-allocate the
     * per-solve workspaces; alloca was unbounded on manifold/island count. */
    int *manifold_island = (int *) malloc ((size_t) manifold_count * sizeof (int));
    int *isl_manifold_count = (int *) malloc ((size_t) island_total * sizeof (int));
    int *isl_manifold_off = (int *) malloc ((size_t) (island_total + 1) * sizeof (int));
    int *isl_manifold_idx = (int *) malloc ((size_t) manifold_count * sizeof (int));
    int *isl_cursor = (int *) malloc ((size_t) island_total * sizeof (int));
    if (!manifold_island || !isl_manifold_count || !isl_manifold_off || !isl_manifold_idx || !isl_cursor) {
        free (manifold_island);
        free (isl_manifold_count);
        free (isl_manifold_off);
        free (isl_manifold_idx);
        free (isl_cursor);
        for (int o = 0; o < manifold_count; o++) {
            int m = world -> manifold_order [o];
            if (!world -> manifold_awake [m]) { continue; }
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter, cfg);
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter + 1, cfg);
        }
        return;
    }
    for (int m = 0; m < manifold_count; m++) {
        rigidbody *ma = world -> manifolds [m].object_a;
        int isl = islands_body_island (world, ma);
        manifold_island [m] = (isl < 0) ? -1 : isl;
    }
    /* Count manifolds per island. */
    memset (isl_manifold_count, 0, (size_t) island_total * sizeof (int));
    for (int m = 0; m < manifold_count; m++) {
        int isl = manifold_island [m];
        if (isl >= 0) { isl_manifold_count [isl]++; }
    }
    /* Build offset table (prefix sum) for scatter. */
    isl_manifold_off [0] = 0;
    for (int i = 0; i < island_total; i++) { isl_manifold_off [i + 1] = isl_manifold_off [i] + isl_manifold_count [i]; }
    /* Scatter manifold indices into per-island buckets, preserving sort order. */
    memcpy (isl_cursor, isl_manifold_off, (size_t) island_total * sizeof (int));
    for (int o = 0; o < manifold_count; o++) {
        int m = world -> manifold_order [o];
        int isl = manifold_island [m];
        if (isl >= 0) { isl_manifold_idx [isl_cursor [isl]++] = m; }
    }
    /* Build active-island list (awake islands with manifolds) in batches of
     * MPE_MAX_POOL_THREADS. DESPOT-2026-10-19: the old code stopped filling
     * at MPE_MAX_POOL_THREADS and solved only that prefix — with more than
     * 8 independent awake islands (routine: >8 separated bodies on a floor)
     * every island past the 8th was silently never solved, its bodies
     * sinking until a lower-index island slept. It also read tasks[0]
     * uninitialized when there were zero awake islands with manifolds
     * (wild mpe_island_task_t on the stack -> crash in a settled scene).
     * Batches keep the disjoint-write property (islands share no bodies). */
    mpe_island_task_t tasks [MPE_MAX_POOL_THREADS];
    int num_active = 0;
    for (int isl = 0; isl < island_total; isl++) {
        if (!world -> island_awake_flags [isl]) { continue; }
        if (isl_manifold_count [isl] <= 0) { continue; }
        tasks [num_active].world = world;
        tasks [num_active].island_id = isl;
        tasks [num_active].manifold_indices = &isl_manifold_idx [isl_manifold_off [isl]];
        tasks [num_active].manifold_count = isl_manifold_count [isl];
        tasks [num_active].dt = dt;
        tasks [num_active].iter = iter;
        tasks [num_active].friction_only = friction_only;
        tasks [num_active].cfg = cfg;
        num_active++;
        if (num_active == MPE_MAX_POOL_THREADS) {
            mpe_pool_parallel_for (0, num_active, mpe_solve_island_range, tasks);
            num_active = 0;
        }
    }
    if (num_active == 0) {
        free (manifold_island);
        free (isl_manifold_count);
        free (isl_manifold_off);
        free (isl_manifold_idx);
        free (isl_cursor);
        return;
    }
    if (num_active == 1) {
        /* Single island - solve serially. friction_only is passed through:
         * the old hardcoded `false` ran full normal solves on this path
         * where the multi-island/serial callers requested friction-only
         * relaxation, over-solving contacts on one shape of scene. */
        for (int k = 0; k < tasks [0].manifold_count; k++) {
            int m = tasks [0].manifold_indices [k];
            if (!world -> manifold_awake [m]) { continue; }
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter, cfg);
            mpe_step_resolve (world, &world -> manifolds [m], dt, friction_only, iter + 1, cfg);
        }
        free (manifold_island);
        free (isl_manifold_count);
        free (isl_manifold_off);
        free (isl_manifold_idx);
        free (isl_cursor);
        return;
    }
    mpe_pool_parallel_for (0, num_active, mpe_solve_island_range, tasks);
    free (manifold_island);
    free (isl_manifold_count);
    free (isl_manifold_off);
    free (isl_manifold_idx);
    free (isl_cursor);
}
/* Parallel per-body integration (same disjoint-write pattern as sanitize). */
typedef struct {
    physics_world *world;
    int start;
    int end;
    float dt;
    const mpe_config_t *cfg;
    unsigned char *joint_membership;
} mpe_integrate_slice_t;
static void mpe_integrate_range (void *data, int start, int end) {
    mpe_integrate_slice_t *s = (mpe_integrate_slice_t *) data;
    for (int i = start; i < end; i++) {
        rigidbody *ib = &s -> world -> bodies [i];
        float step_dt = s -> dt;
        if ((s -> world -> ccd_time_remaining) && (s -> world -> ccd_time_remaining [i] < step_dt) &&
            (s -> world -> ccd_time_remaining [i] > 0.0f)) { step_dt = s -> world -> ccd_time_remaining [i]; }
        bool has_joint = (i < mpe_max_bodies) ? (s -> joint_membership [i] != 0) : false;
        bool contact_free = ((s -> world -> has_contact) ? (s -> world -> has_contact [i] == 0) : false);
        bool have_v0 = (s -> world -> tick_v0 && (s -> world -> tick_v0_capacity >= s -> world -> body_count));
        /* External force => constrained path: the analytic free-flight
         * solution covers gravity+drag only and would drop the force. */
        bool free_flight = contact_free && !has_joint && (ib -> ext_force_this_tick == 0);
        if (free_flight && !have_v0) { free_flight = false; }
        if (free_flight && have_v0) { ib -> velocity = s -> world -> tick_v0 [i]; }
        rb_integrate_position_exact (ib, step_dt, s -> cfg, free_flight);
        ib -> ext_force_this_tick = 0; /* consumed for this tick */
        rigidbody_sanitize (ib);
    }
}
void mpe_parallel_integrate (physics_world *world, float dt, const mpe_config_t *cfg,
                                    unsigned char *joint_membership) {
    int n = world -> body_count;
    if (n <= 0) { return; }
    mpe_pool_init ();
    int threads = s_pool_threads;
    if ((threads <= 1) || (n < 64)) {
        for (int i = 0; i < n; i++) {
            rigidbody *ib = &world -> bodies [i];
            float step_dt = dt;
            if ((world -> ccd_time_remaining) && (world -> ccd_time_remaining [i] < step_dt) &&
                (world -> ccd_time_remaining [i] > 0.0f)) { step_dt = world -> ccd_time_remaining [i]; }
            bool has_joint = (i < mpe_max_bodies) ? (joint_membership [i] != 0) : false;
            bool contact_free = ((world -> has_contact) ? (world -> has_contact [i] == 0) : false);
            bool have_v0 = (world -> tick_v0 && (world -> tick_v0_capacity >= world -> body_count));
            bool free_flight = contact_free && !has_joint && (ib -> ext_force_this_tick == 0);
            if (free_flight && !have_v0) { free_flight = false; }
            if (free_flight && have_v0) { ib -> velocity = world -> tick_v0 [i]; }
            rb_integrate_position_exact (ib, step_dt, cfg, free_flight);
            ib -> ext_force_this_tick = 0; /* consumed for this tick */
            rigidbody_sanitize (ib);
        } return;
    }
    mpe_integrate_slice_t slice;
    slice.world = world;
    slice.dt = dt;
    slice.cfg = cfg;
    slice.joint_membership = joint_membership;
    mpe_pool_parallel_for (0, n, mpe_integrate_range, &slice);
}
/* ---- Parallel CCD clamp ------------------------------------------------
 * Symmetric two-phase sweep. Phase 1 computes every TOI against the
 * tick-start snapshot (bodies are read-only), then the pool returns (a
 * barrier), then phase 2 applies every clamp (disjoint writes to
 * position/velocity/orientation). Without the barrier, one thread's clamp
 * (phase 2) raced another thread's TOI read (phase 1), and the
 * interleaving decided which body stopped — the paranoia_ccd flake, and a
 * tunneling hole for the body that was not clamped. Bitwise identical to
 * serial at any thread count. */
typedef struct {
    physics_world *world;
    float dt;
    const mpe_config_t *cfg;
} mpe_ccd_slice_t;
static void mpe_ccd_toi_range (void *data, int start, int end) {
    mpe_ccd_slice_t *s = (mpe_ccd_slice_t *) data;
    collision_ccd_toi_range_world (s -> world, start, end,
                                   s -> dt, s -> cfg,
                                   s -> world -> ccd_best_tois, s -> world -> ccd_hit_flags);
}
static void mpe_ccd_apply_range (void *data, int start, int end) {
    mpe_ccd_slice_t *s = (mpe_ccd_slice_t *) data;
    collision_ccd_apply_range (s -> world -> bodies, s -> world -> body_count, start, end,
                               s -> dt, s -> cfg,
                               s -> world -> ccd_time_remaining, s -> world -> ccd_best_tois,
                               s -> world -> ccd_hit_flags);
}
void mpe_parallel_ccd_sweep (physics_world *world, float dt, const mpe_config_t *cfg) {
    int n = world -> body_count;
    if (n <= 0) { return; }
    if (!world -> ccd_time_remaining || !world -> ccd_best_tois || !world -> ccd_hit_flags) {
        collision_ccd_sweep_clamp_world (world, dt);
        return;
    }
    mpe_pool_init ();
    int threads = s_pool_threads;
    if (threads <= 1) {
        collision_ccd_sweep_clamp_world (world, dt);
        return;
    }
    mpe_ccd_slice_t slice;
    slice.world = world;
    slice.dt = dt;
    slice.cfg = cfg;
    mpe_pool_parallel_for (0, n, mpe_ccd_toi_range, &slice);
    mpe_pool_parallel_for (0, n, mpe_ccd_apply_range, &slice);
} /* Apply the stateful half of contact processing in broadphase pair order.
 * Detection can run in parallel into disjoint manifold slots, but wake state,
 * contact flags, and inverse inertia are body-owned and may be shared by
 * several pairs. */
void physics_world_prepare_detected_pair (physics_world *world, int index_a, int index_b,
                                                  float dt, const mpe_config_t *cfg,
                                                  collision_data *source, collision_data *manifold) {
    if (!world || !source || !manifold || index_a < 0 || index_a >= world->body_count ||
        index_b < 0 || index_b >= world->body_count) return;
    if (!cfg) { cfg = mpe_world_cfg (world); }
    rigidbody *body_a = &world->bodies[index_a];
    rigidbody *body_b = &world->bodies[index_b];
    bool a_was_sleeping = body_a->is_sleeping;
    bool b_was_sleeping = body_b->is_sleeping;
    if (!a_was_sleeping || !b_was_sleeping) {
        /* MIG WP2 2.4/2.5: novelty is part-scoped. A composite that rolls
         * a new part onto a sleeper is a new contact edge even when another
         * part of the same body pair was already cached. */
        uint8_t edge_part_a = (source->contact_count > 0) ? source->contacts[0].part_a : 0u;
        uint8_t edge_part_b = (source->contact_count > 0) ? source->contacts[0].part_b : 0u;
        bool new_edge = !contact_cache_has_part_pair (world, body_a->object_id, edge_part_a,
                                                      body_b->object_id, edge_part_b);
        if (a_was_sleeping && !body_b->static_state && new_edge) rigidbody_wake (body_a);
        if (b_was_sleeping && !body_a->static_state && new_edge) rigidbody_wake (body_b);
        float wake_lin_sq = cfg->sleep.wake_linear_thresh_sq;
        float wake_ang_sq = cfg->sleep.wake_angular_thresh_sq;
        bool a_fast = !a_was_sleeping &&
            (vector3_length_squared (body_a->velocity) > wake_lin_sq ||
             vector3_length_squared (body_a->angular_velocity) > wake_ang_sq);
        bool b_fast = !b_was_sleeping &&
            (vector3_length_squared (body_b->velocity) > wake_lin_sq ||
             vector3_length_squared (body_b->angular_velocity) > wake_ang_sq);
        if (a_was_sleeping && !body_b->static_state && b_fast) rigidbody_wake (body_a);
        if (b_was_sleeping && !body_a->static_state && a_fast) rigidbody_wake (body_b);
        float deepest = 0.0f;
        for (int i = 0; i < source->contact_count; i++)
            if (source->contacts[i].penetration > deepest) deepest = source->contacts[i].penetration;
        if (deepest > cfg->depenetration.wake_depth_thresh) {
            if (a_was_sleeping) rigidbody_wake (body_a);
            if (b_was_sleeping) rigidbody_wake (body_b);
        }
        collision_prepare_solver (world, source, manifold, dt);
        if (world->has_contact) {
            world->has_contact[index_a] = 1;
            world->has_contact[index_b] = 1;
        }
    }
}

/* ---- Parallel narrowphase --------------------------------------------
 * Per pair, pre-assigned manifold slot (slot == pair index). Workers only
 * write detection results to disjoint slots. Body wake, contact flags, and
 * solver preparation run serially after the barrier in pair order to avoid
 * races when several contacts share a body. */
typedef struct {
    physics_world *world;
    float dt;
    const mpe_config_t *cfg;
} mpe_narrowphase_slice_t;
static void mpe_narrowphase_range (void *data, int start, int end) {
    mpe_narrowphase_slice_t *s = (mpe_narrowphase_slice_t *) data;
    physics_world *w = s -> world;
    for (int p = start; p < end; p++) {
        /* Zero the slot first so non-collided pairs have contact_count=0
         * (slot may contain garbage from a previous tick — malloc'd, not
         * calloc'd). Collided pairs are overwritten by prepare_solver. */
        w -> manifolds [p] = (collision_data) {0};
        w -> manifold_awake [p] = 0;
        int index_a = w -> pair_buffer [p].object_index_a;
        int index_b = w -> pair_buffer [p].object_index_b;
        if ((index_a < 0) || (index_a >= w -> body_count) || (index_b < 0) || (index_b >= w -> body_count)) {
            w -> pair_skipped [p] = 1;
            continue;
        }
        rigidbody *body_a = &w -> bodies [index_a];
        rigidbody *body_b = &w -> bodies [index_b];
        if ((body_a -> is_sleeping) && (body_b -> is_sleeping)) {
            w -> pair_skipped [p] = 1;
            continue;
        }
        /* MIG WP2 2.4: one body pair can emit one manifold per touching
         * part pair, so composite pairs cannot use the one-slot-per-pair
         * parallel mapping. They are detected serially after the barrier
         * (physics_world_process_pair appends to the manifold tail); the
         * ghost scratch is thread-local either way. */
        if ((body_a -> type == object_composite) || (body_b -> type == object_composite)) {
            w -> pair_skipped [p] = 0;
            continue;
        }
        collision_data narrowphase_collision = {0};
        bool collided = mpe_shape_dispatch (w, body_a, body_b, &narrowphase_collision);
        if (!collided) {
            w -> manifold_awake [p] = 0;
            continue;
        }
        w->manifolds[p] = narrowphase_collision;
        w -> manifold_awake [p] = 1;
    }
}
/* Grow the manifold arrays (all four, atomically per step) until at least
 * `needed` slots exist, or the hard ceiling is reached. The step path must
 * call this BEFORE it memsets/processes pair_count slots: the previous
 * single grow attempt ran inside the parallel narrowphase, after the
 * caller had already memset pair_count slots regardless of capacity. */
int physics_world_ensure_manifold_capacity (physics_world *world, int needed) {
    if (!world) { return -1; }
    while (world -> manifold_capacity < needed) {
        if (physics_world_grow_manifolds (world) != 0) { return -1; }
    }
    return 0;
}
/* Forward declaration: the serial fallback below needs the snapshot-aware
 * entry whose canonical definition sits with the stage dispatch helpers. */
/* physics_world_process_pair_cfg: declared in physics_world_internal.h,
 * defined in physics_world.c (solver stage dispatch). */
int mpe_parallel_narrowphase (physics_world *world, int pair_count, int slot_count, float dt,
                                     const mpe_config_t *cfg) {
    if ((pair_count <= 0) || (slot_count <= 0) || (!world) || (!world -> pair_buffer) || (!world -> manifolds) ||
        (!world -> manifold_awake)) {
        return slot_count;
    }
    if (slot_count > world -> manifold_capacity) { slot_count = world -> manifold_capacity; }
    mpe_pool_init ();
    int threads = s_pool_threads;
    /* The parallel path writes each pair's manifold at slot == pair index,
     * so it is only valid when one zeroed slot exists per pair. When the
     * pair count exceeds the growable capacity, fall back to the serial
     * compactor: it grows per collision, counts every collided overflow
     * pair, and never writes past capacity. */
    if ((threads <= 1) || (slot_count < pair_count)) {
        int manifold_count = 0;
        for (int p = 0; p < pair_count; p++) {
            int index_a = world -> pair_buffer [p].object_index_a;
            int index_b = world -> pair_buffer [p].object_index_b;
            if ((index_a < 0) || (index_a >= world -> body_count) || (index_b < 0) || (index_b >= world -> body_count)) { continue; }
            rigidbody *body_a = &world -> bodies [index_a];
            rigidbody *body_b = &world -> bodies [index_b];
            if ((body_a -> is_sleeping) && (body_b -> is_sleeping)) { continue; }
            physics_world_process_pair_cfg (world, index_a, index_b, dt, &manifold_count, cfg);
        }
        /* Return only real manifolds. The old max(compacted, slot_count)
         * reported non-colliding pair slots as contacts, inflating every
         * downstream solve/sort/cache/telemetry scan. */
        return manifold_count;
    }
    bool has_composite = false;
    for (int p = 0; p < pair_count && !has_composite; p++) {
        int ia = world->pair_buffer[p].object_index_a;
        int ib = world->pair_buffer[p].object_index_b;
        if ((ia < 0) || (ia >= world->body_count) || (ib < 0) || (ib >= world->body_count)) continue;
        rigidbody *body_a = &world->bodies[ia];
        rigidbody *body_b = &world->bodies[ib];
        if ((body_a->type == object_composite) || (body_b->type == object_composite)) has_composite = true;
    }
    if (has_composite) {
        /* Composite expansion is order-sensitive; keep deterministic pair order
         * by using the serial path. */
        int manifold_count = 0;
        for (int p = 0; p < pair_count; p++) {
            int index_a = world->pair_buffer[p].object_index_a;
            int index_b = world->pair_buffer[p].object_index_b;
            if ((index_a < 0) || (index_a >= world->body_count) ||
                (index_b < 0) || (index_b >= world->body_count)) continue;
            rigidbody *body_a = &world->bodies[index_a];
            rigidbody *body_b = &world->bodies[index_b];
            if ((body_a->is_sleeping) && (body_b->is_sleeping)) continue;
            physics_world_process_pair_cfg (world, index_a, index_b, dt, &manifold_count, cfg);
        }
        return manifold_count;
    }
    mpe_narrowphase_slice_t slice;
    slice.world = world;
    slice.dt = dt;
    slice.cfg = cfg;
    mpe_pool_parallel_for (0, pair_count, mpe_narrowphase_range, &slice);
    for (int p = 0; p < pair_count; p++) {
        if (!world->manifold_awake[p]) continue;
        int ia = world->pair_buffer[p].object_index_a;
        int ib = world->pair_buffer[p].object_index_b;
        if (ia < 0 || ia >= world->body_count || ib < 0 || ib >= world->body_count) continue;
        collision_data source = world->manifolds[p];
        physics_world_prepare_detected_pair (world, ia, ib, dt, cfg, &source, &world->manifolds[p]);
    }
    int compact_count = 0;
    for (int p = 0; p < pair_count; p++) {
        if ((!world->manifold_awake[p]) || (world->manifolds[p].contact_count <= 0)) {
            world->manifold_awake[p] = 0;
            continue;
        }
        collision_data m = world->manifolds[p];
        unsigned char awake = world->manifold_awake[p];
        world->manifold_awake[p] = 0;
        if (compact_count != p) { world->manifolds[compact_count] = m; }
        world->manifold_awake[compact_count] = awake;
        compact_count++;
    }
    return compact_count;
}
/* Canonical spring pass is weakly linked so spring-less headless test
 * binaries (which omit physics/spring_joint.c for its GL dependency)
 * still link; the GUI engine and TUI link it and get real forces. */
