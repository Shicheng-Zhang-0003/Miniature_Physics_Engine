#ifndef mpe_ecosystem_h
#define mpe_ecosystem_h
/* MPE Ecosystem Interface (MEI) — for module ecosystems like MFS.
 * 
 * An ecosystem is a self-contained collection of modules, configuration,
 * and runtime state that provides a complete simulation domain
 * (e.g. MFS - robotics/field simulation, BioBuzz - ball shooter game).
 * 
 * Ecosystems are loaded as .so files and can attach/detach to worlds.
 * Multiple ecosystems can coexist in different worlds.
 */
#include <stdbool.h>
#include <stdint.h>
/* NOTE: canonical module ABI lives in core/ (src/module/ holds only a
 * stale divergent copy — do not include from there). */
#include "../core/mpe_module.h"
#define MPE_ECOSYSTEM_ABI 1
struct mpe_ecosystem;
typedef struct mpe_ecosystem mpe_ecosystem_t;
/* Ecosystem descriptor — exported by each ecosystem via mpe_ecosystem_desc symbol */
typedef struct {
    uint32_t abi; /* must equal MPE_ECOSYSTEM_ABI */
    const char *name; /* e.g. "mfs-simulator" */
    const char *version; /* e.g. "1.0" */
    const char *author; /* e.g. "MFS Team" */
    const char *description; /* human-readable description */
    bool deterministic; /* true if bit-identical across IEEE targets */
    /* Ecosystem lifecycle */
    int (*attach) (mpe_world_t *world, void **eco_state);
    void (*detach) (mpe_world_t *world, void *eco_state);
    /* Per-tick simulation */
    void (*pre_step) (mpe_world_t *world, float dt, void *eco_state);
    void (*post_step) (mpe_world_t *world, float dt, void *eco_state);
    /* Ecosystem configuration (key=value pairs) */
    int (*config_get) (void *eco_state, const char *key, char *out, int maxlen);
    int (*config_set) (void *eco_state, const char *key, const char *value);
    /* Ecosystem-specific commands (optional) */
    int (*command) (void *eco_state, int argc, char **argv);
} mpe_ecosystem_desc_t;

/* Optional additive view interface (NOT part of the MEI 1 descriptor).
 *
 * A bundle may export:
 *     const mpe_ecosystem_view_hooks_t mpe_ecosystem_view_hooks;
 * The loader resolves that symbol by ecosystem name at attach time; bundles
 * that do not export it are unaffected and the descriptor layout/ABI stays
 * stable. This lets an ecosystem own the first-person camera and contribute
 * a 3D pass without changing MEI 1. */
typedef struct mpe_ecosystem_view_hooks {
    /* Called once per engine frame before the built-in camera tick. Return
     * true when the hook drove/owns the camera this frame, so the engine
     * skips its own game-mode movement and gravity. */
    bool (*tick) (mpe_world_t *world, float dt, void *eco_state);
    /* Called with the engine GL context current, after the frame clear and
     * before rigid-body instance submission. Matrices are column-major
     * float[16]; camera_position/camera_forward are world-space. */
    void (*render) (mpe_world_t *world, const float *projection, const float *view,
                    const float *camera_position, const float *camera_forward,
                    void *eco_state);
} mpe_ecosystem_view_hooks_t;

/* Ecosystem registry API */
int mpe_ecosystem_register (const mpe_ecosystem_desc_t *desc);
int mpe_ecosystem_unregister (const char *name);
const mpe_ecosystem_desc_t *mpe_ecosystem_find (const char *name);
int mpe_ecosystem_count (void);
const mpe_ecosystem_desc_t *mpe_ecosystem_at (int index);
/* Detach everywhere (loader unload path; hooks run pre-dlclose). */
void mpe_ecosystem_detach_everywhere (const char *eco_name);
/* Per-world state for terminal-driven commands (NULL when detached). */
void *mpe_ecosystem_state (mpe_world_t *world, const char *eco_name);
/* Ecosystem management */
int mpe_ecosystem_attach (mpe_world_t *world, const char *eco_name);
int mpe_ecosystem_detach (mpe_world_t *world, const char *eco_name);
void mpe_ecosystem_pre_step (mpe_world_t *world, float dt);
void mpe_ecosystem_post_step (mpe_world_t *world, float dt);

/* Optional view-hook dispatch. Both are no-ops when no attached ecosystem
 * exports mpe_ecosystem_view_hooks. tick returns true when a hook owns the
 * camera; render must be called with the GL context current. */
bool mpe_ecosystem_view_tick (mpe_world_t *world, float dt);
void mpe_ecosystem_render (mpe_world_t *world, const float *projection,
                           const float *view, const float *camera_position,
                           const float *camera_forward);

/* Register built-in ecosystems */
void mpe_register_ecosystems (void);
#endif
