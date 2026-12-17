# 🧊 MINIATURE PHYSICS ENGINE (MPE) — v16R1

<img width="4426" height="1820" alt="Screenshot from 2026-10-25 15-16-11" src="https://github.com/user-attachments/assets/84b771cd-dc79-4f86-9b46-ca9b0f26dd4a" />
<img width="4426" height="1820" alt="Screenshot from 2026-10-25 15-16-42" src="https://github.com/user-attachments/assets/c707edb4-1eb6-4ca6-b53a-7d9c2835803a" />
<img width="4426" height="1820" alt="Screenshot from 2026-10-25 15-17-02" src="https://github.com/user-attachments/assets/b66b8a59-709d-4b41-94a3-93b8fb868eb0" />

## Vibe Coded Industries Production 1

> **STATUS: stable, verified 2026-12-17 (active development).** Quick profile
> 137/137 checks green (0 blocking, 4 informational — incl. the PotatoWorld
> ecosystem gate), canonical C suite
> 120 total (118 blocking physics/MIG/CAD/audit gates + 2 diag-informational),
> MFS unified suite 38/38 gates green (5 gated pass / 0 fail, 12 info-diags),
> determinism matrix `{gcc, clang} × {-O0, -O2} × MPE_THREADS=1/4/8` pinned to
> one 12-island state hash (`82eb2bde`). Last full-profile record
> (2026-12-17): 416 checks / 414 passed / 2 xfailed / 32 informational /
> 0 failed / 0 blocking; MGB 44/0. Remaining
> xfails are documented pre-existing limitations, not regressions.
>
> **Active head:** `v16R1` (external tag/release: `V1.6-RC1`, pushed 2026-11-22). GTK4
> port with a modular kernel, per-world config, no kernel global
> simulation state, MIG composite/hull/void train, CAD editor model
> (per-design undo/clipboard, spec-persisted part properties), wired
> 7/8/9 CAD menus driven by a headless menu-logic brick, and a three-pane
> CAD workspace (feature tree, property/tool inspector with subtract tools
> and derived analysis, view navigation). Build from `v16R1/src`; verify
> from the repository root with
> `python3 tools/test_runner.py --profile quick`.

**License:** GPL-3.0 · **Language:** C · **UI:** GTK4 · **Renderer:** OpenGL
3.3 Core (via libepoxy) · **Windowing:** GTK4 + X11/Wayland

## 📋 Overview

MPE is a custom-built **3D rigid-body physics engine and real-time rendering
pipeline**, written entirely in **C**.

The headless core uses libc, libm, libdl, and pthreads. The interactive engine
adds GTK4 and OpenGL through libepoxy; GTK4 chooses X11 or Wayland at runtime.
`mpe-tui` additionally needs ncurses.

It is built around four priorities: **mathematical transparency**,
**cache-efficient data layouts**, **deterministic simulation**, and
**real-time scaling**. Supported plugin points are broadphase, solver,
narrowphase shape-pair handlers, and per-world tick modules through the stable
C ABI (`core/mpe_module.h`). Joints remain engine-managed.

Read the full overview in [`docs/OVERVIEW.md`](docs/OVERVIEW.md).

## 🎮 Quick Start

```bash
sudo apt update
sudo apt install build-essential pkg-config libgtk-4-dev libepoxy-dev
# Optional, for the mpe-tui terminal debugger:
sudo apt install libncurses-dev

cd v16R1/src
make clean
make
./engine
```

`-Werror` is on by default (`WARNINGS_AS_ERRORS=1`); opt out with
`make WARNINGS_AS_ERRORS=0` for legacy toolchains.

Controls: `W A S D` move, mouse look (left-click to lock, `Escape` to
release), `Space` jump/fly, `0` toggles Game/Debug, `1` opens the debug
terminal, `F5`–`F11` run validation scenes. Full table and platform notes:
[`docs/QUICKSTART.md`](docs/QUICKSTART.md).

## 📚 Read Next

| Document | Contents |
|---|---|
| [`docs/OVERVIEW.md`](docs/OVERVIEW.md) | Design priorities and modular kernel |
| [`docs/API_REFERENCE.md`](docs/API_REFERENCE.md) | Public C API for embedders and module authors |
| [`docs/MODULE_TUTORIAL.md`](docs/MODULE_TUTORIAL.md) | Write, build, and hot-load your first module |
| [`docs/GLOSSARY.md`](docs/GLOSSARY.md) | Project vocabulary and audit-tag decoder |
| [`docs/WHATS_NEW.md`](docs/WHATS_NEW.md) | Current head highlights (v16R1, MIG/WP7/WP8 updates) |
| [`docs/QUICKSTART.md`](docs/QUICKSTART.md) | Build, run, and controls |
| [`docs/VERIFICATION.md`](docs/VERIFICATION.md) | Test profiles, gates, external validation |
| [`docs/LIMITATIONS.md`](docs/LIMITATIONS.md) | Headline limitations |
| [`docs/VERSION_HISTORY.md`](docs/VERSION_HISTORY.md) | Release history and lineage |
| [`docs/INDEX.md`](docs/INDEX.md) | Complete documentation index |

## 🧪 Verify

```bash
python3 tools/test_runner.py --profile quick
```

Use `--profile physics` for isolated legacy/paranoia cases and `--profile full`
for all suites and sanitizers. See [`docs/VERIFICATION.md`](docs/VERIFICATION.md).

---

**License:** GPL-3.0. See [`LICENSE`](LICENSE).
