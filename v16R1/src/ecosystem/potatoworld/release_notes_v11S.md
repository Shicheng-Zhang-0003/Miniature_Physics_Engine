# PotatoWorld v11S — release notes

**GitHub release:** V1.1-Stable · **Internal designation:** v11S (stable)
**Base engine:** MPE v16R1 (GTK4) · **Previous release:** v10S (standalone)

## What this is

v11S is the first PotatoWorld release that does not ship its own engine.
The standalone v10S game tree (its own fork of the engine) is retired;
PotatoWorld is now a **module ecosystem for MPE**: an MEI ABI 1 bundle,
`potatoworld`, plus the `potatoworld-sim` MPI ABI 2 tick module, loaded
and auto-attached by the engine at startup. You run the engine, press
`potatoworld enter` in its debug terminal, and you are in first person
on seeded voxel terrain — mining, placing, jumping, with the original
game's HUD (crosshair, hearts, hunger, held-item label, hotbar) back on
screen.

The standalone v10S code remains in this repository's git history
(`ecb57e4` and earlier) for reference.

## What's new in v11S (vs v10S)

- **Module-ecosystem port**: the whole v10S game layer — voxel world,
  Perlin terrain, player/inventory/survival, DDA raycast, hold-to-break,
  AABB player collision, falling blocks — rebuilt as a portable headless
  core with explicit per-world state (no process-global player/camera).
  Multiple worlds can run PotatoWorld independently at once.
- **Engine integration**:
  - Startup auto-load/attach of the bundle in the MPE engine
    (`MPE_NO_POTATOWORLD=1` opts out; `MPE_POTATOWORLD_ENTER=1` starts
    straight in first person).
  - Optional additive ecosystem **view hooks**: the bundle owns the
    camera (`tick`) and contributes a 3D pass (`render`) without any MEI
    ABI change. Old bundles without the symbol are unaffected.
  - Dedicated `potatoworld` terminal command (auto-loads/attaches on
    first use) alongside the generic `eco command potatoworld …`.
- **First-person play in-engine**: mouse look (click viewport to lock),
  WASD + sprint, jump, one-block step-up, gravity; LMB-hold mining with
  crack overlay, RMB placing, hotbar selection.
- **Keybind modes (Scene Menu `9` → option `7`)**: toggle between the
  original engine keybinds and Ecosystem keybinds, where digits `1`–`8`
  drive the hotbar instead of opening engine menus. `9` stays reserved
  in both modes so the toggle is always reachable.
- **Restored HUD**: crosshair, hearts/hunger rows, `Holding: …` /
  `Aiming: … (Breaking n%)` label and the 9-slot hotbar, fed by a new
  bundle HUD-snapshot export and drawn by the engine overlay while the
  view is active.
- **Rigidbody↔voxel bridge**: dynamic sphere/cube bodies colliding with
  the sandbox are pushed out of solid voxels after each engine step, so
  engine physics objects and the voxel world interact.
- **Headless command surface** for scripting/testing without the view:
  `info`, `seed`, `get`, `set`, `raycast`, `break`, `hold`, `release`,
  `place`, `spawn`, `pos`, `teleport`, `collide`, `mode`
  (see `potatoworld help` / `readme.md`).

## Playing it

From the MPE tree (`475-MPE/v16R1/src`):

```
make potatoworld_ecosystem.so
./engine          # bundle auto-loads + attaches
```

In the engine: `0` (debug mode), `1` (terminal), `potatoworld enter`.
Click the viewport to lock the mouse. `WASD` move, `Space` jump,
`Shift` sprint, LMB hold break, RMB place. Press `9` then `7` for
Ecosystem keybinds so `1`–`8` select hotbar slots. `potatoworld exit`
returns to the sandbox camera.

Full controls, commands, config keys and caveats: see `readme.md`.

## Building standalone

This repository root is the plugin folder. `make all` finds the sibling
MPE checkout automatically on this machine; anywhere else pass
`MPE_SRC=/path/to/475-MPE/v16R1/src` explicitly. Outputs:
`potatoworld_ecosystem.so` (bundle) and
`plugins/mpe_potatoworld_sim.so` (standalone tick module).

## Verification

- PotatoWorld: 97 core checks + 159 loader checks, 0 failures
  (worldgen, break/place, collision, two-world independence, bundle
  lifecycle/unload pinning, view enter/tick/exit, hotbar digit delivery,
  HUD snapshot, unsupported-body filtering).
- Engine: clean `-Werror` build; runtime auto-load and first-person
  view exercised live; MPE quick suite 134/134, 0 blocking failures.

## Known caveats

- `deterministic=false` (honest): core math still uses libm, not
  `det_math.h`; no cross-libm bit-identical claim.
- Legacy block/item registries and the terrain-noise scratch table are
  shared static tables reinitialised on attach/regen — do not
  attach/regen concurrently from multiple threads. Per-world simulation
  state is independent.
- Hotbar slot 9 remains the engine scene-menu key in both keybind modes.
- The rigidbody bridge handles sphere/cube bodies only.
- The engine must run from `v16R1/src` for the loader's `ecosystem/`
  path jail.

## Requirements

- MPE v16R1 (GTK4) for in-engine play; libepoxy/GTK4 dev files to build.
- Linux (plugin build is `.so`-based; Windows paths in the makefiles are
  present but untested for this release).
