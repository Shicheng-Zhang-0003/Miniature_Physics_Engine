/* MIG WP4 4.6c: the miniature CAD WINDOW — a real GL viewport you sit
 * inside and edit with. See ui_input/cad_window.c for the full design
 * (own GtkGLArea context + inline shaders + unit meshes, orbit camera,
 * click-pick/drag-move, the whole verb set driving cad_editor.c's
 * landed model, persistence staged through the shared mig_spec_store).
 *
 * WP4 4.6d lifted the dead-code ruling (the user's connect call): key
 * 2 in the FREE state opens/closes this window (simulation_input_dispatch
 * -> cad_window_toggle, the resize-panel T pattern). WP4 4.6e completed
 * the connect: P / the Spawn button push the design into the SHARED
 * world through the engine's public MIG API physics_world_add_composite
 * (validated first by the gated cad_build seam) — this TU is the ONLY
 * place the 4.6 family touches the physics world; the editor model
 * itself (cad_editor.c) stays world-free BY DESIGN, which is what
 * keeps it gateable. The design model (cad_editor.c) and the view
 * math (cad_view_math.c) the window drives are gated; the window
 * itself is GUI-only and suite-unlinked.
 */
#ifndef cad_window_h
#define cad_window_h

#include "../cad/cad_editor.h"

/* Open the CAD window (or close it if already open — a toggle, like
 * the 4.4 panel). The design persists across close/reopen. */
void cad_window_toggle (void);

/* 1 while the window is open. The input dispatch uses this to scope the
 * CAD menu digits (7/8/9) to the CAD context. */
int cad_window_active (void);

/* The window's own design — the ONLY model the CAD menus edit. NULL until
 * the first toggle initializes it. Callers must not keep a copy: all CAD
 * verbs mutate this single struct in place. */
cad_design *cad_window_design (void);

/* Apply the design's editor-only standard view preset and ortho mode to
 * the window's camera. Called by the thin menu wrapper after a VIEW or
 * ORTHO action, so the GTK camera is a renderer of model state, never a
 * second source of truth. Plain orbit/pan/fit move only this camera. */
void cad_window_sync_view_state (void);

/* Publish a headless menu result on the CAD status line (the event log
 * push is the menu wrapper's job; this is the visible half). `bad`
 * selects the error styling without changing the text. */
void cad_window_report (const char *status, int bad);

/* Rebuild the feature tree and property panel from the window's ONE
 * design. Selection/flag/property edits call this after the model verb;
 * it never mutates the design itself. */
void cad_window_refresh_panels (void);

#endif /* cad_window_h */
