/* `potatoworld` terminal command — one-word entry to the PotatoWorld
 * first-person voxel view.
 *
 *   potatoworld                same as `potatoworld status`
 *   potatoworld enter          take over the camera (first-person view)
 *   potatoworld exit           restore the sandbox camera
 *   potatoworld <cmd> [args]   forwarded to the bundle command interface
 *                              (see `potatoworld help`)
 *
 * The bundle is auto-loaded and attached to the primary world on first
 * use (startup normally does this already; see root_gtk.c). If the .so is
 * missing the error says exactly what to build/run by hand. The engine
 * must be running from v16R1/src: loader paths are CWD-relative and
 * jailed to ecosystem/.
 */
#include "../core/mpe_platform.h"
#include "term_priv.h"
#include "../core/mpe_loader.h"
#include "../ecosystem/mpe_ecosystem.h"
#include "../core/physics_world.h"
#include <stdio.h>

#define POTATOWORLD_BUNDLE_PATH "ecosystem/potatoworld/potatoworld_ecosystem.so"
#define POTATOWORLD_ECO_NAME "potatoworld"

/* Resolve desc+state for the primary world, loading/attaching the bundle
 * when needed. Returns 0 with out_desc/out_state set, or -1 (already
 * reported) when the bundle cannot be made live. */
static int potatoworld_ensure_live (const mpe_ecosystem_desc_t **out_desc, void **out_state) {
    physics_world *w = physics_world_get_primary ();
    const mpe_ecosystem_desc_t *d = mpe_ecosystem_find (POTATOWORLD_ECO_NAME);
    if (!d) {
        char err [512] = {0};
        if (mpe_loader_load (POTATOWORLD_BUNDLE_PATH, err, sizeof (err)) != 0) {
            term_err ("mpe: potatoworld: bundle not loaded and auto-load failed");
            if (err [0]) {
                term_err (err);
                term_err ("\n");
            }
            term_err ("mpe: potatoworld: build it with `make potatoworld_ecosystem.so` "
                      "(from v16R1/src), or load by hand: mod load " POTATOWORLD_BUNDLE_PATH "\n");
            return -1;
        }
        d = mpe_ecosystem_find (POTATOWORLD_ECO_NAME);
    }
    if (!d || !d -> command) {
        term_err ("mpe: potatoworld: bundle loaded but exposes no command interface\n");
        return -1;
    }
    void *st = mpe_ecosystem_state (w, POTATOWORLD_ECO_NAME);
    if (!st) {
        if (mpe_ecosystem_attach (w, POTATOWORLD_ECO_NAME) != 0) {
            term_err ("mpe: potatoworld: attach failed (from v16R1/src run: "
                      "eco attach potatoworld)\n");
            return -1;
        }
        st = mpe_ecosystem_state (w, POTATOWORLD_ECO_NAME);
    }
    if (!st) {
        term_err ("mpe: potatoworld: attach reported ok but no live state\n");
        return -1;
    }
    *out_desc = d;
    *out_state = st;
    return 0;
}

void cmd_potatoworld (int argc, char **argv) {
    (void) argv;
    const mpe_ecosystem_desc_t *d = NULL;
    void *st = NULL;
    if (potatoworld_ensure_live (&d, &st) != 0) {
        return;
    }
    if (argc < 2) {
        static char *status_argv [] = {(char *) "status"};
        if (d -> command (st, 1, status_argv) == 0) { term_ok ("mpe: potatoworld: ok\n"); } else {
            term_err ("mpe: potatoworld: status failed\n");
        } return;
    }
    if (d -> command (st, argc - 1, &argv [1]) == 0) { term_ok ("mpe: potatoworld: ok\n"); } else {
        term_err ("mpe: potatoworld: command failed (try: potatoworld help)\n");
    }
}
