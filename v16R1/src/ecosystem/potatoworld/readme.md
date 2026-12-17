# PotatoWorld — Minecraft-style voxel module for the MPE engine

PotatoWorld is a voxel block game (seeded terrain, first-person movement,
hold-to-break mining, block placing, hotbar/inventory, survival stats,
rigidbody-vs-voxel collision) ported from the old standalone v10S game into
the **MPE v16R1 module ecosystem** system. It plays *inside* the engine:
the engine auto-loads it at startup, and one terminal command puts you in
first person on the terrain.

This folder is canonical. It lives in two places, kept identical:

- in the engine tree: `475-MPE/v16R1/src/ecosystem/potatoworld/`
- standalone: this folder is the root of the `7254-PTWD` repository
  (the old standalone-engine tree that PotatoWorld originally grew up in
  was retired and replaced by this module tree; the standalone game code
  remains in that repo's git history before the replacement commit).

## Quick start

Build from the engine tree and run the engine **from `v16R1/src`**
(the plugin loader only accepts CWD-relative paths jailed under
`ecosystem/`):

```
make potatoworld_ecosystem.so     # bundle + standalone tick plugin
./engine                          # auto-loads + attaches potatoworld
```

Then, in the engine window:

1. Press `0` — debug mode.
2. Press `1` — open the debug terminal.
3. Type `potatoworld enter` — you are in first-person view on the terrain.
   Click the viewport once to lock the mouse.
4. Play: `WASD` move, `Space` jump, `Shift` sprint, mouse look,
   LMB hold to break the aimed block, RMB to place the selected block.
5. Press `9`, then `7` — switch keybinds to **Ecosystem** mode so digits
   `1`–`8` select your hotbar instead of opening engine menus.
6. `potatoworld exit` in the terminal returns you to the sandbox camera.
   (`9` → `7` again switches keybinds back to Engine.)

While the view is active you get the original game's HUD back: crosshair,
hearts and hunger rows (top-left), a `Holding: …` label naming the thing
in your hand (plus `Aiming:` and break progress), and the 9-slot hotbar
along the bottom with the selected slot highlighted.

Environment shortcuts: `MPE_POTATOWORLD_ENTER=1 ./engine` starts straight
in the first-person view; `MPE_NO_POTATOWORLD=1` disables startup
auto-load.

## Building

In the engine tree:

```
make -C ecosystem/potatoworld all        # bundle + standalone plugin
make -C ecosystem/potatoworld test       # core test + loader test
make -C ecosystem/potatoworld loadtest   # export checks + loader test
make -C ecosystem/potatoworld clean
```

Standalone (this folder as its own root, engine checked out as a sibling
project): plain `make all` / `make test` work — the makefile probes a few
candidate locations for the engine headers (`core/math3d.h`). To be
explicit anywhere:

```
make all MPE_SRC=/path/to/475-MPE/v16R1/src
```

Outputs:

| artifact | what it is |
|---|---|
| `potatoworld_ecosystem.so` | MEI bundle `potatoworld` (exports `mpe_ecosystem_desc`, `mpe_module_desc`, `mpe_ecosystem_view_hooks`, `potatoworld_hud_snapshot`) |
| `plugins/mpe_potatoworld_sim.so` | standalone MPI tick module `potatoworld-sim` (headless; no view/HUD) |
| `build/potatoworld_core_test` | headless core/module test binary |
| `build/potatoworld_loader_test` | dlopen/registry/attach integration test (run with CWD = engine `src`) |

Shipped plugin objects build `-O3 -ffp-contract=off -fPIC`; tests `-O0`.
`-MMD -MP` dependency tracking is required because plugin objects compile
against engine struct layouts (`physics_world`, `rigidbody`). The bundle
and plugin are thin: only PotatoWorld objects, engine symbols resolved
against the host at `dlopen` (the engine links `-rdynamic`; the bundle
also declares its own libepoxy dependency for the GL renderer). The root
engine makefile delegates here: `make potatoworld_ecosystem.so`, and the
target is part of `everything` / `install` / `clean`.

## Layout

```
potatoworld/
  readme.md                  this file
  makefile                   bundle, plugin, tests, loadtest
  potatoworld_ecosystem.c    MEI descriptor: attach/detach, config, commands
  core/                      portable headless simulation (no GTK/GL)
    potatoworld.h/.c         per-world state, break/place, collision, spawn
    world.h/.c               chunk grid, Perlin terrain, falling blocks
    chunk.h/.c               voxel storage + dirty flag
    block.h/.c               block types, tags, tool affinities
    item_registry.h/.c       item types (placeable blocks, tools, food)
    player.h/.c              player_t: stats, inventory, survival tick
    raycast.h/.c             DDA voxel raycast
  modules/potatoworld_sim/
    potatoworld_sim.h/.c     MPI tick module + live-state lookup
  render/                    engine view bridge (bundle only)
    block_render.h/.c        GL chunk-mesh renderer + crack overlay
    potatoworld_view.h/.c    first-person camera/input bridge, HUD snapshot
    potatoworld_hud.h        HUD snapshot struct shared with the overlay
  tests/
    potatoworld_core_test.c      core + module hooks + lifecycle
    potatoworld_loader_test.c    dlopen bundle/plugin end-to-end
  plugins/                   standalone module build output
  build/                     objects + test binaries (gitignored)
```

Include convention: engine headers via `-I$(MPE_SRC)` first
(`core/math3d.h`, `core/physics_world.h` resolve to the engine pin), then
`-I$(PW)` for PotatoWorld-internal headers. No `../` crosses.

## Playing in the engine

### Controls (first-person view)

| input | action |
|---|---|
| click viewport | lock the mouse (the locking click never breaks/places) |
| mouse | look |
| `W A S D` | move / strafe (`Shift` sprint) |
| `Space` | jump |
| LMB hold | break aimed block (progress cracks shown; bedrock unbreakable) |
| RMB click | place selected block against aimed block |
| `1`–`8` | hotbar select — **Ecosystem keybind mode only** (below) |
| `Esc` | release the pointer lock (view stays active) |

Player position is the **head/camera** position; feet are at
`position.y - 1.8`, eye height 1.62. Spawn is a safe terrain point near
(64, 64). Movement is Minecraft-ish: walk 4.3 m/s, sprint ×1.3, gravity
−28 m/s², jump 8.4 m/s, one-block step-up via `potatoworld_move_player`,
full AABB-vs-voxel resolution via `potatoworld_collide_player`.

### Keybind modes — Scene Menu `9` → option `7`

The engine's own digit keys (`0` debug, `1` terminal, `2` CAD, `5` module
menu, `6` config, `7` velocity, `8` spawner) originally sat on top of the
game's hotbar keys. The scene menu (`9`) gained option 7,
**Keybinds: Engine / Ecosystem (module pack)**, which toggles keyboard
ownership at runtime:

- **Engine mode** (default): original engine keybinds, untouched.
- **Ecosystem mode**: engine-only keys (digits `0`–`8`, numpad digits,
  F5–F11, `P/O/T/E/R/F`, IJKL steering, robot keys, arrows/Enter) stop
  arming engine latches; digits `1`–`8` are delivered to the ecosystem
  view tick as hotbar selection. `WASD`/`Space`/`Shift`/`Esc` still latch
  (both binding sets share them). Key *releases* are never gated, so
  nothing can stick. CAD/config/module modal menus keep their own keys
  in either mode.
- **`9` stays reserved in both modes** so the scene menu — and therefore
  the way back to Engine binds — is always reachable. Hotbar slot 9 is
  the one casualty; slots 1–8 are free in Ecosystem mode.

The toggle is runtime state (`input_status.ecosystem_keybinds_active`),
not persisted to config. Note `7` *inside* the scene menu is now this
toggle; the velocity menu is still `7` outside the scene menu.

### HUD

While the view is active the engine overlay shows the restored
original-game HUD, fed by the bundle's exported
`potatoworld_hud_snapshot()` (resolved by name per frame; hidden whenever
it reports inactive, so the sandbox HUD is unchanged otherwise):

- crosshair (emphasized in view)
- hearts row from `health`, hunger row from `hunger` (blue hearts while
  creative; hunger dimmed in creative, as in the original)
- `Holding: <name> xN | Aiming: <block> (Breaking n%)` label
- 9-slot hotbar: icon glyph, item name and stack count per slot, selected
  slot highlighted gold

## Terminal commands

Two equivalent front doors, both operating on the primary world:

- `potatoworld <cmd> …` — the dedicated command. Auto-loads the bundle
  and attaches it on first use, so in normal play this is all you need.
- `eco command potatoworld <cmd> …` — the generic ecosystem path
  (needs `mod load ecosystem/potatoworld/potatoworld_ecosystem.so` +
  `eco attach potatoworld` first if auto-load was skipped/detached).

Bundle commands (`potatoworld help` in-game):

| command | effect |
|---|---|
| `enter` / `exit` / `status` | first-person view control + HUD state |
| `info` | seed, player, selected block, body count summary |
| `seed [n]` | query, or regenerate the world with seed `n` |
| `get <x> <y> <z>` | block id + name at a position |
| `set <x> <y> <z> <block>` | set block (id or name) |
| `raycast <o> <d> [max]` | DDA ray query |
| `break <o> <d>` | instant break (soft blocks only: hardness ≤ 0.2) |
| `hold <o> <d>` / `release` | hold-to-break aim input / cancel |
| `place <o> <d>` | place selected block (right-click semantics) |
| `spawn` | spawn the 4 demo showcase bodies |
| `pos` | player position/velocity/stats |
| `teleport <x> <y> <z>` | move player (head position) |
| `collide` | resolve player-vs-voxel collision once |
| `mode <survival\|creative\|adventure\|spectator>` | game mode |

Config keys (`eco config` API): `seed` (get/set; set regenerates),
`selected_block` (get id / set id or name, air rejected), `player_pos`
(get, `"x,y,z"`). Unsupported keys return −1 honestly. Commands and
config always resolve the live module state of the world owning the
ecosystem state passed in — never a process-global primary.

For dirt/stone/logs, `break` is instant-only for soft blocks; use `hold`
and step the world (in-engine, the view's LMB-hold does this live).
Bedrock (`hardness == -1`) is unbreakable.

Manual load/unload sequence (when needed):

```
mod load ecosystem/potatoworld/potatoworld_ecosystem.so
eco attach potatoworld
eco detach potatoworld
mod unload ecosystem/potatoworld/potatoworld_ecosystem.so
```

Standalone tick module (no ecosystem/view):

```
mod load ecosystem/potatoworld/plugins/mpe_potatoworld_sim.so
mod attach potatoworld-sim
mod detach potatoworld-sim
mod unload ecosystem/potatoworld/plugins/mpe_potatoworld_sim.so
```

## How it hooks into the engine

Engine-side changes are additive only; MEI ABI stayed 1:

- **Lifecycle**: ecosystem `attach` registers the inner MPI module via
  `physics_world_attach_module` and verifies live state; `detach` exits
  the first-person view first (restoring the sandbox camera) then
  detaches the module. Ecosystem `pre_step`/`post_step` stay `NULL` —
  the engine tick table dispatches the inner module's hooks inside
  `physics_world_step`, so defining both would double-step.
- **Tick split**: module `pre_step` runs `potatoworld_update` (falling
  blocks, survival tick, hold-to-break); `post_step` runs
  `potatoworld_rigidbody_voxel_collide` after engine integration,
  pushing dynamic sphere/cube bodies out of solid voxels (other body
  types are left to their owning modules). **Both hooks are inert while
  the first-person view is inactive** — the terrain shares the sandbox
  scene's coordinates but is not rendered outside the view, so an
  ungated collision pass made invisible voxel walls that trapped
  sandbox bodies. Attach alone changes nothing (determinism included);
  gameplay starts at `potatoworld enter`.
- **Optional view hooks** (the one additive interface): a bundle may
  export `mpe_ecosystem_view_hooks` (tick + render). The engine resolves
  it by ecosystem name at attach and stores it per attachment. `tick`
  runs before the built-in camera tick; returning true owns the camera
  for that frame. `render` runs in the GL context with the frame's
  column-major projection/view matrices. Old bundles without the symbol
  are unaffected.
- **HUD snapshot**: `potatoworld_hud_snapshot` exported by this bundle;
  the engine overlay resolves it per frame and shows the restored
  original HUD only while the view is active.
- **Startup auto-load**: `root_gtk.c` loads and attaches the bundle
  after `physics_world_init` + camera/input init (init cleanup detaches
  modules, so order matters). Missing bundle = loud warning, engine
  still runs. `MPE_NO_POTATOWORLD=1` opts out.
- **Keybind toggle**: scene-menu option 7 flips
  `input_status.ecosystem_keybinds_active`; the key handler then stops
  arming engine-only latches and delivers digits for the view tick.

## Lifecycle, ABI, determinism

- `potatoworld` ecosystem: MEI ABI 1, version `1.0`, author
  "PotatoWorld", `deterministic=false`.
- `potatoworld-sim` module: MPI ABI 2, kind `generic`, version `1.0`,
  `deterministic=false`, `stage_detach=NULL`.
- Each attached world owns an independent heap `potatoworld_state_t`
  (~1 MiB; the 128×64×128 voxel grid). Two worlds attached at once keep
  fully separate seeds/edits/player (tested).
- `mpe_loader_unload` refuses with `E_BUSY` while any world still owns
  an ecosystem or inner-module attachment — detach everywhere first.
- Determinism is honestly `false`: core math still uses libm
  (`floorf`, `sqrtf`, …) rather than `core/det_math.h`. Same machine +
  same libm + fixed dt is stable; no cross-libm bit-identical claim.

## Tests

```
make test        # 108 core checks + 159 loader checks, 0 failures expected
make loadtest    # nm -D export checks + loader test
```

Coverage: worldgen/`set`/`get`/raycast, hold-to-break timing, place,
instant-break rules, teleport/collide/mode, demo-body spawn,
rigidbody-voxel push-out (sphere/cube; cylinder regression test ensures
unsupported types are left alone), bundle attach/detach/unload pinning,
two-world independence, standalone plugin lifecycle, first-person
enter/tick-owns-camera/exit-restores-camera, ecosystem-digit hotbar
delivery, HUD snapshot contents, and the view-inactive regression gate
(module attached, view inactive ⇒ a sandbox sphere rests on the engine
floor untouched, then collides once the view activates). Loader tests
must run with CWD = engine `src` (the loader's `ecosystem/` jail; the
makefile handles this). Both suites are wired into the engine test
runner (`python3 ../../tools/test_runner.py --profile quick|full` runs
them as the `potatoworld-tests` gate) so a green engine run now covers
this ecosystem too.

## Caveats

- **Legacy static tables**: `core/block.c` registry, `core/item_registry.c`
  registry and `core/world.c` terrain `perm[512]` remain process-wide
  static tables. The registries now initialise exactly once
  (`pthread_once`) and whole terrain generations are serialised by a
  mutex, so concurrent attach/regen can no longer observe half-reset
  tables; per-world *simulation* state stays independent (interleaved
  stepping is tested). No process-global player/camera/GL state remains.
- **Tick prerequisite**: `physics_world_step()` early-returns when
  `body_count <= 0` (existing engine contract), so module hooks fire
  only in worlds with at least one body. Tests add a static anchor body;
  real worlds have bodies already.
- **Rigidbody bridge scope**: only `object_sphere` and `object_cube`
  bodies are pushed out of voxels; cylinders/composites/hulls/custom
  shapes are untouched (they have their own collision paths). The bridge
  iterates `phys->bodies`/`body_count` because MPE publishes no body
  iterator (same precedent as `ecosystem/mfs`). Resolution is iterative
  deepest-penetration (≤4 rounds, bounds rescanned per round); friction
  and ground angular damping apply once per tick. The bridge still runs
  post-step (after the engine solver), so voxel contacts are positional
  push-outs reconciled by the solver next tick, not solver contacts.
- **Slot 9** is reserved for the engine scene menu in both keybind
  modes; hotbar selection by keyboard covers slots 1–8 in Ecosystem
  mode.
- **Standalone-copy loader test**: the loader test expects the bundle at
  `ecosystem/potatoworld/…` under the engine CWD, i.e. it exercises the
  in-engine-tree copy. From a standalone root-level copy, `make all` and
  the core test are fully standalone; run `make loadtest` from the
  engine tree.

## History

PotatoWorld began as a standalone Minecraft-like game built on early MPE
(the v10S line in the `7254-PTWD` repository). Per the final commit of
that line, development continued as a module ecosystem on current MPE
instead of a standalone branch. The simulation core was ported headless
first (no process-global player/camera coupling; explicit per-world
state), then the engine gained the additive view-hooks interface, the
keybind-mode toggle, startup auto-load and the restored HUD. The
standalone tree was then retired: this folder replaced it wholesale, and
the old game remains available in git history.
