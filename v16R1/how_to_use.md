# Miniature Physics Engine — User Guide
### v16R1 Guide (GTK4 + modular kernel)

---

## Starting the Engine

From the `src/` directory, run:

```
./engine
```

The window opens in Game Mode by default. Left click anywhere inside the window to lock the mouse. Press Escape to release it.

---

## Modes

The engine has two modes, toggled with the `0` key at any time.

**Game Mode** is the default. Gravity applies to the camera, WASD movement is grounded, you can jump, and the world has boundaries — objects and the camera are contained within a 500×500×500 unit box.

**Debug Mode** removes all boundaries and gravity from the camera. WASD flies freely in the direction you're looking. Use this for placing objects precisely, inspecting scenes from any angle, or spawning objects in mid-air.

The current mode is shown in the top-left status bar.

---

## Camera Controls

| Input | Game Mode | Debug Mode |
|---|---|---|
| Mouse | Look around | Look around |
| W A S D | Walk (grounded, inertia) | Fly in look direction |
| Space | Jump | Fly up |
| Shift | — | Fly down |
| I J K L | — | Steer camera (mouse-free) |
| Escape | Release mouse | Release mouse |

In Game Mode, releasing WASD does not stop instantly — horizontal momentum bleeds off over a short distance, giving natural arc through the air when jumping while moving.

---

## Driving Robots (Keyboard)

No controller needed: with the MFS bundle loaded and a robot spawned,
these keys drive the **currently selected** robot (`ftc select <i>` to
switch; gamepad BACK cycles the same selection). The gamepad owns motion
while connected — keys take over when no pad is present.

| Keys | Drive |
|---|---|
| `G` / `B` | Forward / back |
| `V` / `N` | Strafe left / right |
| `C` / `M` | Rotate left / right |
| `,` hold (`<`) | Run the intake (release stops it) |
| `.` press (`>`) | Shoot one carried ball (once per press — holding does not machine-gun) |

Opposing pairs cancel (G+B, V+N, C+M); axes combine, so G+N arcs
forward-right. Releasing all keys brakes to a stop and holds (same as
the gamepad's no-input brake) — never coasts. Keys are ignored while
typing in the debug terminal or microvim, and focus loss clears them,
so no stuck-drive surprises.

---

## Spawning Objects

**Enter** spawns an object in front of the camera. Hold Enter for 0.3 seconds to begin rapid-fire spawning.

The active spawn type is shown in the status bar — eight kinds: **sphere,
cube, cylinder, prism, pyr4, pyr3, icosa, ell** (the last five are the
WP2.6 convex-hull catalog). To configure spawning, press `8`:

```
8 → Spawner Menu
  1 → Sphere settings
    1 → Mass
    2 → Radius
  2 → Cube settings
    1 → Mass
    2 → Size (half-extent)
  3 → Current spawn type (8-way cycle: sphere → cube → cylinder → prism →
      pyr4 → pyr3 → icosa → ell; Up/Down cycles, Enter confirms + closes)
  4 → Cylinder settings
    1 → Mass
    2 → Radius
    3 → Half-length (axle, local X)
    (Enter closes the screen)
  5 → Hull Settings (the three dials are SHARED by all five hull kinds)
    1 → Mass
    2 → Size (s)
    3 → Height (h)
    4 → Hull Contacts: ON/OFF  (toggles composite.hull in place — this is
        the only GUI path to that flag; the 6 config menu has no Composite
        page)
    (Enter closes the screen)
```

Each leaf option opens a text input dialog where you type the value directly and press OK.

**Hull prerequisites:** hull shapes need Hull Contacts ON
(`composite.hull = 1`) or every hull spawn is refused — the HUD stats line
shows ` | HullRef:N` counting refused spawns, and the one-time terminal note
names the fix path (Spawner Menu > 5: Hull Settings > 4). The same rule
applies to the TUI's `touch` verb (it refuses loudly instead of placing a
no-contact ghost; only the C API `physics_world_add_hull` accepts flag-0
placement — the body simulates but makes no contacts). Hull bodies also
simulate, render, and persist in scene v203 (catalog kind + `(s,h)` stamps;
older scene files still refuse type 5 with `Error SVF06`).

---

## Selecting Objects

Right click an object to select it. The status bar updates to show the object's type, index number, position, and speed.

Keyboard-only alternative (Debug Mode): press `R` to select via raycast from the camera.

Once selected:

| Input | Action |
|---|---|
| `E` | Open / close the object property menu |
| `F` | Apply an impulse force (launches the object) |
| Middle mouse click | Delete the object |

The object property menu:

```
E → Object Menu
  1 → Mass
  2 → Radius (spheres only — no effect on cubes)
  3 → Friction (kinetic; static auto-set to kinetic + 0.1)
  4 → Immovable toggle (Up/Down to toggle, Enter to save)
  5 → Mark for Joint
  6 → Link Joint (if another object is marked) / Colour Selection
  7 → Colour Selection (if joint link available)
```

Mass, radius, and friction open a text input dialog. Immovable objects have zero inverse mass — forces and collisions do not move them, making them useful as static walls or floors.

---

## CAD Editor (MIG Design Model)

The CAD editor is a headless design model for MIG composite bodies in
`v16R1/src/cad/`, with a GTK4 window in `v16R1/src/ui_input/cad_window.c` and
page-driven numeric menus in `v16R1/src/ui_input/cad_menus.c` (model-level
first).

**Current capabilities (WP8 first slice, model/API + menu driver):**
- Typed part adds (sphere/cube/cylinder, plus void subtraction verbs),
  transforms (move/set_position, rotate degrees, snap, duplicate/array),
  delete/selection semantics.
- Multi-level undo/redo (`cad_undo_multi`/`cad_redo_multi`), selection
  groups, mirror, align/distribute, copy/paste clipboard, per-part color/name
  properties, and distance measurement.
- Build seam: `cad_build` composes through MIG bridge; void-aware designs
  route through `mig_void_make_bridge`.
- Persistence: frozen MIG spec grammar save/load for supported spec fields.
- Menus (first slice): keys 7/8/9 are CAD pages (engine derived — each number
  can open a menu). 7 = selection/placement (1=next, 2=prev, 3=clear,
  0=place@0, G/J/L move X/Y/Z, 4=del, 5=dup@0, 7=close);
  8 = add/transform (1=sphere, 2=cube, 3=cylinder, 4-8 transform, 9=page 9,
  0=root); 9 = group/clipboard (1=undo, 2=redo, 3=group, 4=ungroup, 5=members,
  6=copy, 7=paste, 8=measure, 9=mass, 0=root). Numeric verbs are model/API;
  GUI/TUI wiring for all menu rows follows later.

**Current limits:**
- WP8 model verbs are API-level in this slice; GUI/TUI wiring for
  group/mirror/align/clipboard/properties/measurement is not complete.
- Per-part color/name/group are not yet persisted by frozen spec grammar
  (v2 void grammar exists; color/name/group need explicit format decision).
- `make everything` audit not run in the WP8 first-slice commit.

See `v16R1/docs/MIG_BUILD_PLAN.md`, `v16R1/docs/MIG_SPEC.md`, and
`cad/cad_editor.h` for contracts.

## Debug Terminal

In Debug Mode, press `1` to open the **POSIX-style debug terminal**. In Game Mode the terminal is read-only; mutating commands require Debug Mode.

The terminal presents the physics world as a virtual filesystem:

| Path | Contents |
|---|---|
| `/obj` | All rigid bodies |
| `/joint` | All spring joints |
| `/world` | World variables (gravity, drag, friction) |
| `/camera` | Camera state |
| `/spawner` | Spawner settings |

Common commands:

| Command | Effect |
|---|---|
| `ls`, `ll` | List objects or joints |
| `cat /obj/3` | Inspect object 3 |
| `touch new.sph` | Spawn a sphere |
| `touch new.cube` | Spawn a cube |
| `touch new.cyl` | Spawn a cylinder |

The GUI terminal's `touch` knows the three primitives only (sph/cube/cyl).
Hull kinds are spawned from the Spawner Menu (see *Spawning Objects*) or the
TUI's `touch <sphere|cube|cyl|prism|pyr4|pyr3|icosa|ell> [x y z] [s h mass]`
(hulls need `composite.hull=1`; the size/mass tail is hull-only, omitted =
`s=h=1 m=1`).
| `rm 3` | Delete object 3 |
| `rm -rf /obj/all` | Delete all objects |
| `mv 3 /pos/0/10/0` | Teleport object 3 |
| `mv 3 /vel/0/20/0` | Apply impulse to object 3 |
| `ln 1 2` | Create a spring joint between objects 1 and 2 |
| `ln -s 1 2` | Create a soft spring joint |
| `chmod static 3` | Make object 3 immovable |
| `chown 5.0 3` | Set object 3 mass to 5 kg |
| `kill -STOP 3` | Put object 3 to sleep |
| `kill -CONT 3` | Wake object 3 |
| `kill -9 3` | Delete object 3 |
| `ps aux` | List all objects with state |
| `top` | Show fastest-moving objects |
| `df` | Show capacity usage |
| `export GRAVITY=-2.0` | Change world gravity |
| `mod ls` | List loaded physics modules |
| `mod load ./ecosystem/capsule/mpe_capsule.so` | Hot-plug a foreign shape |
| `mod attach capsule-shape` | Attach a module to the world |
| `diag` | Engine self-report: every error source, with counts and recent records |
| `diag tail 50` | Last 50 diagnostic records only |
| `diag sources` | Per-source error/warn totals |
| `diag on` / `diag off` | Live mirror: echo each new error here as it happens (on when the terminal opens) |
| `diag clear` / `diag status` | Forget all records / show mirror + ring state |
| `mod use-solver seq-impulse` | Swap the solver backend |
| `mod load ecosystem/mfs/mfs_ecosystem.so` | Load the MFS robotics bundle |
| `eco attach mfs-simulator` | Attach the bundle to the primary world |
| `eco command mfs-simulator help` | List bundle commands |
| `ftc spawn` | Spawn an FTC robot (5203 26.9 mecanum, at origin) |
| `ftc select [i]` | Show/set the CONTROLLED robot (drive/intake/shoot/telemetry act on it; gamepad BACK cycles the same selection) |
| `ftc drive 0 tank 1 1` | Drive robot 0 forward (persists until changed) |
| `ftc drive 0 mecanum 0 1 0` | Strafe robot 0 right |
| `ftc drive 0 stop` | Stop robot 0 |
| `ftc telemetry 0` | Pose, odometry, battery, per-wheel state |
| `ftc list` | List all robots |
| `ftc preset 26.9` | List matching motor presets |
| `eco config mfs-simulator get shooter_rpm` | Read bundle config |

Type `help` for the full command list or `man <command>` for usage. `Ctrl+L` clears the screen. `Escape` closes the terminal.

---

## Terminal Debugger (`mpe-tui`)

A terminal-only companion binary: a live inspector and a scriptable
state-dump suite (needs only ncurses; no GTK/OpenGL):

```bash
cd v16R1/src
make mpe-tui
./mpe-tui                         # live ncurses inspector (needs a TTY)
./mpe-tui --snapshot 600          # one full state dump (pipeable, diffable)
./mpe-tui --stream 600 --every 60 # dumps every 60 ticks
./mpe-tui --snapshot 10 --scene tower|pendulum|springlab|f10|demo|stress|ccd
./mpe-tui --snapshot 60 --scene demo --solver seq-impulse --broadphase hash
```

Scenes: `demo` (everything), `tower`, `pendulum`, `springlab` (zero-g
vacuum, scene-local config), `f10` (validation replica), `stress`
(300 mixed bodies + every joint type + CCD ball), `ccd` (60/144/300 m/s
wall battery). Each scene runs on its own config copy, so vacuum and
torture settings never leak between runs.

Live screens (`1`–`5`, `Tab` cycles): body overview, per-object
characteristics + mathematics (quaternion, euler, inertia tensors, momentum,
energy), joint/constraint detail with live endpoint geometry, pairwise scene
graph, help. Keys: `j/k` select, `Space` pause, `s` single-step, `+/-`
time scale, `/` filter, `q` quit. Snapshot sections (`[engine]`, `[body i]`,
`[springs]`, `[constraints]`, `[pairs]`, `[islands]`, `[stats]`,
`[result]`) are fixed-format and deterministic, and report pool usage
(`bodies=n/cap`, `cacheCount=n/cap`). `make tui-smoke` checks
every scene dumps finite state.

The TUI shell (`--shell`) is a full terminal: `touch <sphere|cube|cyl|
prism|pyr4|pyr3|icosa|ell> [x y z] [s h mass]` spawns (WP2.6 hull kinds
included; hulls need `export composite.hull=1` first, and the optional
size/mass tail is hull-only — omitted = `s=h=1 m=1`), `env`/`export
KEY=value` reach the live config registry, and `config save|load|reset`
round-trips `status/engine.cfg`.

---

## Configuration System (Key 6)

Press `6` to open the **Configuration Menu**. The full registry is **92
tunables in 15 categories**; the menu's two pages expose the **13**
GUI-reachable categories (both pages' digit keys are routed, `6` closes):
`composite` and `mfs` are registry-only here — TUI `export` or
`engine.cfg` reach them (see `CONFIG.md` §1), and `composite.hull` also has
an in-GUI toggle on the Spawner Menu → `5: Hull Settings` screen.

The menu is organised into 13 categories:

| Category | Parameters |
|---|---|
| World | Gravity, drag, floor friction, rolling resistance |
| Timestep | Solver iterations, max substeps, speed clamps |
| Sleep | Sleep/wake thresholds, timer |
| Solver | Penetration slop, bias, restitution, friction |
| Depenetration | Correction factor, max correction, slop |
| Broadphase | Cell size, multiplier, max span |
| Joints | Max acceleration, spring k, damping |
| Boundary | Floor slop values |
| Spawner | Per-type mass/size dials (sphere, cube, cylinder, and the shared hull Mass/Size s/Height h), speed, friction, overlap attempts |
| Body Defaults | Restitution, friction per type |
| Camera | Speed, sensitivity, jump height |
| Render | Light position, ambient, specular |
| UI | Change rates, spawn timing |

Navigation:
- Select a category number to view its parameters
- Select a parameter number to edit it via dialog
- `0` goes back / more categories
- `6` closes the menu
- Parameters marked `[D]` require Debug Mode to edit

Config is saved to `status/engine.cfg` on exit and loaded on startup.

---

## Module Configuration (Key 5)

Press `5` to open the loaded kernel module's own configuration menu — the 6 menu, but per module system. With the `mfs` ecosystem bundle loaded (`mod load ecosystem/mfs/mfs_ecosystem.so`, same bundle the FTC game ships in) the menu offers the whole shooter plane; every value applies to the next launch-state computation, so the purple predictor line and fired balls retune together:

| Parameter | Stock | Range | Drives |
|---|---|---|---|
| Shooter launch elevation (deg) | 65 | 20–80 | The gamepad's stick-centred launch angle (right-stick ±30 around it) and the fleet's default aim state; the auto-solve keeps its own search band |
| Launch speed (m/s) | 9 (≈3550 rpm wheel-equivalent) | 3–14 | Muzzle speed before the trigger's power scaling |
| Launch backspin (rad/s) | 15 | 0–30 | Ball rotation for Magnus lift (yaw-projected lateral axis) |
| Launch power floor | 0.30 | 0.05–0.95 | Minimum trigger power registered by any shot |

A module without the `mpe_module_config` contract stays inert on `5`, and the scene-menu `5` (Reset Defaults, key `9` first) is untouched. Polish keys: `1`–`n` edit a parameter (dialog prefills the live value), `9` resets ALL module parameters to stock, `0`/`6` close. The contract is resolved at call time, so `mod unload`/reload swaps the menu contents immediately.

### Terminal Config Commands

In the debug terminal:
- `env` — list all parameters grouped by category
- `export KEY=value` — set a parameter (e.g., `export world.gravity=-2.0`)
- `config save` — save config to file
- `config load` — reload config from file
- `config reset` — reset all parameters to defaults

### F11 Config Torture Test

Press `F11` to randomise the 87 fixed-seed tunables to extreme bounded values
(the five opt-in keys are skipped without consuming RNG draws) and run
a 60-second long-run validation. This stress-tests the engine under
adversarial parameter combinations (each press uses the next seed, printed
for bisection). F11 is a **robustness verdict only**: PASS means the run
completed with no NaN and no body lost below the world floor; speeds are
reported, never gated (under extremes, perpetual fall/creep and column
buckling can be the TRUE outcome). Every report also prints the 10-cube
column state — `stack column: standing`, or `TOPPLED at tick N` with the max
horizontal drift — so a fallen column can never hide behind the verdict:
PASS is then qualified as "robustness only; column toppled, not a stability
proof". The 0.05 m cube-overlap bound is gated by the fixed-seed headless
suite case `f11_torture` (`make test_suite`), not by the GUI run.

Torture pins the documented convergence prerequisites: gravity −17…−1,
≥96 solver iterations, `sleep.enable = 1` (the tall-tower equilibrium
includes the sleep optimizer), `solver.warm_start_damping = 0` (cold;
nonzero damping is experimental and unstable under extreme regimes), and
`boundary.safety_net_enabled = 1` (an operational guardrail, not a physics
knob). Material/world extremes stay fully random. The randomizer covers
binary int parameters such as `sleep.enable` (an old `% range` bug always
selected the minimum). F10 at defaults keeps the full settle verdict
(final < 0.25 m/s, run-max < 2.0 m/s past the 2 s opening transient). After
the test, use key 6 → Reset Defaults or terminal `config reset` to restore
normal behaviour.

### Truth-validation switches

- `sleep.enable = 0` (terminal `export sleep.enable=0`, debug-only) disables
  the sleep optimizer so the solver alone must settle the scene.
- `nice_value` is a per-object settle tool, not physics: keep 0 for truth.
- `world.drag` is linear-viscous retention (`c = −ln(drag)`), not quadratic
  aero; `1.0` is vacuum truth.

---

## Module System (Hot-Plug Physics)

Every pipeline stage is swappable at runtime through the Module
Interface (`src/core/mpe_module.h`, ABI v1):

- **Shapes** — custom bodies (`object_custom`, id ≥ 100) dispatch via the
  pair registry. Example: `ecosystem/capsule/mpe_capsule.c`.
- **Backends** — `hash` broadphase and `seq-impulse` solver are the
  builtins; foreign ones register under their own names.
- **Tick modules** — `pre_step`/`post_step` hooks (force fields, motors,
  loggers) attach per world.

In the debug terminal: `mod ls`, `mod load <file.so>`,
`mod unload <name>`, `mod attach|detach <name>`,
`mod use-broadphase|use-solver <name|builtin>`. In TUI:
`--broadphase NAME --solver NAME`. Each world carries its own config,
so two worlds can run different physics side by side.

Lifetime rules (all enforced, all tested by `loader_lifecycle`):
- Paths are jailed under `ecosystem/<member>/.../<name>.so`, relative
  to the process working directory (normally `v16R1/src`).
- `mod unload` refuses with "busy" while any live world still references
  the code (attached tick module, active stage backend). Detach/reset
  first, then retry. Unload otherwise detaches every live world,
  resets aliasing stage slots to builtin, and purges leftover pair
  handlers pre-`dlclose`.
- Builtins (`hash`, `seq-impulse`, the six collision pairs) refuse
  silent takeover; foreign stages register under their own names.
- Pair handlers must self-unregister in a destructor (see
  `ecosystem/capsule/mpe_capsule.c`); tick hook tables are snapshotted, so hooks
  may attach/detach mid-tick.
- Ecosystem bundles export `mpe_ecosystem_desc` (loader precedence over
  any inner `mpe_module_desc`): `mod load ecosystem/mfs/mfs_ecosystem.so`.

### Reading failures

Nothing reports a bare "something went wrong". Every rejection is named,
coded, and traced to the engine line that decided it — on stderr, in the
event log, and live in the debug terminal:

| Command | Effect |
|---|---|
| `diag` | per-source totals + the last 25 records |
| `diag tail 50` | last 50 records |
| `diag sources` | totals only |
| `diag on` / `diag off` | live mirror (on automatically when the terminal opens) |
| `diag clear` / `diag status` | reset / show state |

Attach failures are distinct codes, not one `-1`: `-2` = plugin built against
a different ABI (**rebuild the plugin**), `-4` = all 16 module slots in use
(the record lists the occupants), `-5` = the module's own attach hook
refused (its code is passed through), `-6` = module has no name. Loader
failures distinguish `no such file`, a path outside `ecosystem/`, a stale
`.so` already loaded, `dlopen` failure, and a missing descriptor.
Full table: [`docs/DIAGNOSTICS.md`](docs/DIAGNOSTICS.md).

---

## S2 Molecular Bridge (`s2-bridge`)

> Linux/POSIX only — the bridge spawns `s2tui` with `fork`/`exec` and has no
> Windows build. Not available under MSYS2/MSVC.

Displays a live S2 petri dish inside MPE. Display-only and one-way: `s2tui`
is the simulation, positions flow S2 → MPE only, and nothing is written back.

```bash
# run the engine from v16R1/src, then in the debug terminal:
mod load ecosystem/mgb/build/mgb_bridge.so
mod attach s2-bridge
```

Configuration:

| Variable | Meaning |
|---|---|
| `MGB_S2TUI_BIN` | absolute path to `s2tui`. If set but unusable, attach **fails loudly** — it never silently falls back to a different binary |
| `MGB_OX` / `MGB_OY` / `MGB_OZ` | stage offset, default `0 20 -60`, changeable live without a rebuild |

**The dish does not move or vibrate.** Phase 0 stages one snapshot: bodies
are static, bonds are zero-force render lines, and the refresh cadence is not
wired yet. Treat it as a live snapshot viewer.

**If the screen is empty:** the renderer frustum-culls silently, so a
successful attach can still place everything off-screen. Run `diag` and read
the `STAGED_BOUNDS` line — it gives the real centre, extent and radius range.
The default `(0,20,-60)` sits on the default camera axis (camera at
`(0,20,50)`, looking down −Z, 45° vertical FOV, so anything more than 22.5°
off that axis is culled). If you have moved the dish elsewhere, set `MGB_O*`.

---

## Driving FTC Robots

The MFS robotics bundle (`ecosystem/mfs/mfs_ecosystem.so`) hot-plugs
through the same module system. Full session from the debug terminal:

```
mod load ecosystem/mfs/mfs_ecosystem.so   # load the bundle
eco attach mfs-simulator                  # attach it to the primary world
ftc spawn                                 # mecanum robot, 5203 26.9, at origin
ftc drive 0 tank 1 1                      # full forward (persists until changed)
ftc telemetry 0                           # pose, odometry, battery, wheels
ftc drive 0 stop                          # stop
```

Notes:
- `ftc spawn [preset-substr] [mecanum|tank] [x y z]` — e.g.
  `ftc spawn 50.9 tank 2 0 -3`. Presets list via `ftc preset [substr]`.
- Drive commands persist: the tick module re-applies them every tick
  until `stop` or a new command. The simulation must be stepping (the
  engine steps continuously while open).
- A tile floor is required for traction. `spawn` adds a 20×20 Coulomb
  slab (top y=0, μ 1.0/0.8) automatically when the world has no
  floor-like body, and says so. Without frictional contact, drive
  commands produce slip-regime artifacts instead of motion.
- `ftc list` shows every robot with live odometry; a `SLIP` tag marks
  ticks where roller thrust bypassed the wheel encoders (structurally
  unobservable strafe — fused from chassis motion, flagged honestly).
- Bundle config: `eco config mfs-simulator get shooter_rpm`
  (module_1 game state); bundle verbs via `eco command mfs-simulator
  <spawn|drive|list|telemetry|help> [...]` — the same surface the
  `ftc` commands drive through.
- Detach with `eco detach mfs-simulator`, unload with
  `mod unload ecosystem/mfs/mfs_ecosystem.so` (refused while referenced).

## BIOBUZZ Regulation Field

The 2026-2027 game field in regulation dimensions (Competition Manual V1
§9–§10; see `ecosystem/mfs/docs/FTC_SPECS.md` → BIOBUZZ section for the
sourced numbers). From the debug terminal (bundle loaded + attached):

```
ftc biobuzz          # build 144 in field + hive/flowers/zones, stage 40+16
ftc biobuzz spawn    # 4 robots at regulation starts (red -X, blue +X) + preloads
ftc biobuzz score    # Table 10-2 breakdown: tips, cells, flowers, gardens, leave/park
ftc biobuzz enter red   # spend a tip unlock: tray nectar into play at the loading zone
```

Shooting the hive: the stock full-power lob (9 m/s at 65°) outranges the
field — from any legal spot it smacks the frame or the cell undersides,
never drops in. Score the up-cells with soft steep lobs:

```
ftc shoot 0.65 70   # power 0.3..1.0, elevation 20..80 deg (defaults 1.0, 65)
```

Park ~1.1 m out from the mouth (wall-adjacent facing it), fire, and watch
the purple predictor (it previews your last aimed shot — full-power 65°
until aimed shots exist). On the gamepad the RT trigger value is the
power and right-stick Y sets elevation (up = steeper, centred = 65°);
Y fires full-power at stick elevation.

Notes:
- `ftc biobuzz` builds the regulation field *inside* the arcade practice
  pad (regulation walls at ±1.83 m; the pad surface is the outside ground
  for alliance areas and trays). Re-running is a no-op (state-verified).
  `scene_clear` first for a fresh field.
- Clearing the world (scene menu `9 3`, terminal `rm -rf /obj/all`,
  loading a scene) forgets the WHOLE league — robots, balls, bucket,
  BIOBUZZ pieces and scores, selection — so `ftc spawn` works immediately
  after. (Previously the fleet survived the clear and spawn refused with
  "one robot already".)
- Staging follows §10.3 exactly: 4 pollen per flower, 4 per garden, 4
  preloaded per robot (absent robots' sets go to their loading zone),
  3 nectar per up-cell, 5 per alliance tray.
- Hive tips are weight-census events (~8 pollen / ~5 nectar per the field
  walkthrough): the hive re-poses mirrored, the load spills, the alliance
  unlocks one tray nectar. No match clock and no fouls (human refs);
  `score` reports live predicates — you label AUTO vs TELEOP.
- `ftc biobuzz spawn` stages a full 2v2 (red1/red2 on −X, blue1/blue2 on
  +X) at regulation starts with preloads. One controller drives one robot
  at a time: `ftc select <i>` (or the gamepad BACK button) switches which
  robot the sticks, intake/shoot/eject, telemetry, follow-camera and shot
  predictor act on. Switching stops the deselected robot first (drive
  commands persist, so a silent switch would strand a runaway).
- The arcade league (`ftc spawn` + bucket, intake/shoot) is untouched and
  coexists on the same pad.

### Gamepad Feel

Sticks run through an expo curve (x^1.5, endpoints preserved) so small
corrections are fine and full deflection still gives full command —
linear sticks handed the driver the whole yaw runaway with millimeter
precision. The plant itself caps sustained yaw ~4.4 rad/s (governor +
active damper; see `ecosystem/mfs/docs/KNOWN_FAILURES.md` →
[YAW-HANDLING]) instead of spinning past 13 rad/s, and hard braking on
release still stops dead. If it still feels darty, drive with smaller
stick motions: expo rewards that. No pad at all? The G V B N C M keys
drive the selected robot (see Driving Robots above). Button map: START toggles control,
BACK cycles the controlled robot, LB+RB e-stop, LT hold = intake,
RT/A = shoot (RT analog = shot power, right-stick Y = elevation, centred = stock 65°), B = eject.

## Validation Tests

The engine includes built-in test keys for stability validation:

| Key | Test |
|---|---|
| F5 | Spawn a 10-cube stability stack |
| F6 | Spawn sleeping cube + moving projectile (sleep/wake test) |
| F7 | Editor torture test: select, joint, delete, reset |
| F8 | Spawn stress test: up to 300 mixed objects (repeatable: each batch stacks above the last) |
| F9 | Print validation report to console |
| F10 | Long-run validation: 3600 ticks (60 seconds) of idle stability |
| F11 | Config torture (robustness verdict — see above) |

F10 spawns a predefined scene (Coulomb floor slab + stack + pile + spheres) and monitors for NaN values, fallen objects, and residual motion over 60 seconds, printing `PASS` or `FAIL` to the console at completion. The floor is load-bearing: without frictional contact the pile disperses instead of settling (measured 0/27 asleep, KE=30 at 60 s); with it the scene settles dead calm (27/27 asleep, KE=0, run-max 0.0). Verdict thresholds: final speeds < 0.25/0.5, post-transient run-max < 2.0.

---

## World Settings

Press `7` to open the world and viewpoint settings:

```
7 → Settings Menu
  1 → Spawning
    1 → Launch velocity
    2 → Spawn friction (applied to newly spawned objects)
  2 → Viewpoint
    1 → Movement speed
    2 → Jump height (metres)
  3 → World (shortcuts into the same values as menu 6)
    1 → Gravity (m/s², negative = downward)
    2 → Air resistance coefficient (0.1–1.0; lower = more drag)
    3 → Surface friction (floor kinetic friction)
    4 → Rolling resistance coefficient
    5 → Solver iterations per tick (1–128)
```

Toggle-style menus (Immovable, spawn type) use `Up`/`Down` to flip and `Enter` to confirm. Change-rate values (`ui.change_rate_*`) remain editable via menu 6 or the terminal.

---

## Saving and Loading

Press `9` to open the scene menu:

```
9 → Scene Menu
  1 → Save current scene
  2 → Load saved scene
  3 → Exit engine
```

Scenes are saved to `status/scene.dat` (v203: LE fields, stable IDs, CRC32 footer, atomic tmp→rename). Saving overwrites any existing file. Loading clears the current scene and replaces it entirely. Bodies (sphere/cube/cylinder incl. position, velocity, orientation, colour, mass, friction, restitution, static/kinematic/sleep/nice_value/stable ID+generation) plus spring joints and revolute/fixed/distance/prismatic/rope joints (anchors, axes, motors, limits) are saved and restored. Composites persist in a dedicated part-slice section (MIG WP3); hulls persist in the v203 hull section as catalog kind + `(s,h)` stamps and are rebuilt on load (v202 and older still refuse type 5 with `Error SVF06`). Files v130/v140/v150/v151/v152/v153/v200/v201/v202 load via the legacy/sectioned readers (IDs remapped, cylinders become spheres pre-R3-04).

**Joint truth:** the solver supports spring, revolute, fixed, prismatic, distance, and rope constraints (see them live in `mpe-tui --scene demo`). The in-engine menus create spring joints; scene v200 persists springs + revolute/fixed/distance/prismatic/rope. Fixed/distance/prismatic/rope currently have no in-engine creation UI — solver + persistence + TUI-demo only.

**Known limitations:** Per-object config (beyond nice_value) is not persisted. Big-endian hosts unsupported: little-endian only; big-endian fails at compile time (scene_saving.c #error).

---

## Physics Reference

All values are in SI units (metres, kilograms, seconds).

| Property | Default (Sphere) | Default (Cube) |
|---|---|---|
| Mass | 1.0 kg | 2.0 kg |
| Radius / Size | 0.5 m | 0.5 m half-extent |
| Restitution (bounce) | 0.5 | 0.5 |
| Kinetic friction | 0.2 | 0.3 |
| Static friction | 0.3 | 0.4 |
| World gravity | −9.81 m/s² | — |
| Air drag coefficient | 0.99 | — |
| Physics timestep | 60 Hz fixed | — |

The engine uses a fixed 60 Hz physics timestep with an accumulator, allowing up to 5 physics ticks per rendered frame to prevent spiral-of-death. Each physics tick runs 64 sequential-impulse solver iterations by default (timestep.solver_iterations, 1–128), giving stable collision resolution for stacked objects and rolling behaviour. Rolling resistance applies contact-patch torque (Hertz patch, shared-patch split for body-body); static/kinetic Coulomb friction uses a two-tangent disc clamp.

Objects with linear speed below **0.01 m/s** (`sleep.linear_thresh_sq = 0.0001`) and angular speed below **0.035 rad/s** (`sleep.angular_thresh_sq = 0.0012`, about 2°/s) for the configured duration are put to sleep automatically to prevent floating-point jitter.

---

## Object Colour Coding

Each object has painted equatorial axis rings to make rotation visible:

- **Red ring** — lies in the YZ plane, shows rotation around the X axis
- **Green ring** — lies in the XZ plane, shows rotation around the Y axis
- **Blue ring** — lies in the XY plane, shows rotation around the Z axis

Spheres default to blue. Cubes default to orange. Both can have their colours changed via the object property menu (option 6/7 → Colour Selection).

---

## Performance

The engine consumes approximately 1 MB of additional RAM per 1136 objects spawned. An initial run uses roughly 105 MB at rest.

Broadphase collision detection uses a 3D spatial hash grid and runs once per physics substep, keeping performance stable at high object counts. Tested on a Core Ultra 5 125H with Intel Arc Graphics at 2880×1880 resolution under X11.

---

## Known Limitations

**S2 bridge:** `s2-bridge` stages a single snapshot — no motion or
vibration — because staged bodies are static and bonds carry `k = 0`. See
[S2 Molecular Bridge](#s2-molecular-bridge-s2-bridge).

**Wayland:** supported. The GTK4 port uses Wayland-safe input (no X11
pointer warping); the mouse locks via cursor capture and works under both
Wayland and X11 sessions.

**Scene format:** v201 saves bodies (stable IDs, sleep, damping) plus spring and revolute/fixed/distance/prismatic/rope joints and composite part-slice section; v202 adds per-part `is_void` for void-bearing composites; v203 adds a hull section that persists catalog kind plus `(s,h)` stamps and rebuilds geometry on load (v202-and-older files containing type 5 still fail closed with `SVF06`). CRC32 footer and atomic write. Fixed/distance/prismatic/rope have no in-engine creation UI yet (solver + persistence + TUI only). Legacy v130/v140/v150/v151/v152/v153/v200 load via legacy/sectioned readers. Truth labels: `world.drag` is linear-viscous (not quadratic aero); `nice_value`/`angular_damping_scale` are NON-PHYSICAL settle tools (0/1.0 = truth); `sleep.enable=0` runs sleepless truth validation; boundary walls are a plastic safety net, not material contact.

**CAD/WP8:** CAD editor model has WP8 model verbs, but GUI/TUI wiring for
groups/mirror/align/distribute/clipboard/properties/measurement is incomplete
in this slice. Per-part color/name/group are not yet persisted in frozen MIG
spec grammar; treat them as model-level until a format decision lands.

---

## Object Types
The engine supports primitive, composite, and custom object types:
- **Sphere** — spawned via `touch new.sph`, spawner menu, or `Enter`
- **Cube** — spawned via `touch new.cube`, spawner menu, or `Enter`
- **Cylinder** — spawned via `touch new.cyl`, spawner menu, or `Enter`; axle along local X, correct `I = ½·m·r²` inertia, exact flat-cap contacts, dedicated instanced mesh
- **Composite (MIG)** — multi-part rigid bodies built via `physics_world_add_composite` / CAD build seam; parts/hulls/voids follow MIG rules. Scene v201/v202 persistence covers supported composite records; v203 additionally persists catalog hull bodies as kind plus `(s,h)` stamps (geometry is rebuilt on load).
- **Custom** (`object_custom`, id ≥ 100) — foreign shapes via hot-plugged pair handlers. Example: capsule (`ecosystem/capsule/mpe_capsule.c`): segment + radius with bounding invariant `radius = √(h²+rc²)` (engine owns `radius` for broadphase; `sanitize` preserves it). Custom bodies render as cubes.

---

## Installation (Ubuntu 24.04 LTS)

Install dependencies:

```bash
sudo apt install gcc make libgtk-4-dev libepoxy-dev
```

Build:

```bash
cd v16R1/src
make
```

Run:

```bash
./engine
```

Verification profiles (run from the repository root; no display is needed):

```bash
python3 tools/test_runner.py --profile quick   # harness checks + canonical C suite
python3 tools/test_runner.py --profile physics # plus isolated legacy + paranoia cases
python3 tools/test_runner.py --profile full    # engine, MFS, TUI, ASan + UBSan repeats
python3 tools/test_runner.py --list            # discovered test inventory
```

Every run writes JSON and JUnit summaries and command logs below `temp/qa_runs/`; the newest 10 runs are kept (`MPE_KEEP_QA_RUNS` overrides).

The engine has been tested on Ubuntu 24.04.4 LTS. Intel MacOS users may attempt to install the same dependencies via Homebrew, but this is unsupported. Windows is unsupported as a release target: a build exists via MSYS2/MinGW (see `BUILD.md`) but is not CI-proven.

For release validation, follow [RELEASE_GATES.md](RELEASE_GATES.md) and the scripts in `validation/`.
