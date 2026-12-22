#!/usr/bin/env python3
"""MPE verification runner.

Profiles:
  quick    Python runner-contract tests and the canonical C regression suite
           (120 cases incl. 2 informational diags; full suite re-run under 5
           regimes default/light/heavy/brittle/sticky via MPE_TEST_REGIME).
  physics  quick + every isolated legacy case (30) and all paranoia cases (15).
  full     physics + ASan/UBSan suite, MFS robotics (38 gated), TUI snapshots
           (9 files), engine build + check-flags.

All run artifacts are written below the project-local temp/qa_runs directory.
The newest MPE_KEEP_QA_RUNS directories are retained (default 10); older ones
are pruned so full-profile runs do not grow without bound. This module uses
only the Python standard library.

Strict contract: suite cases that print [SKIP] (self-skipped coverage) fail
the run unless --allow-skip is given; [XFAIL] markers are surfaced in the
summary counts but never block. Registry floors: MIN_SUITE_ENTRIES=72,
MIN_LEGACY_ENTRIES=30, MIN_PARANOIA_ENTRIES=15; summary contract requires
Total == registry size and Blocking failures == 0.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable, Sequence


PROJECT_ROOT = Path(__file__).resolve().parent.parent
PROJECT_TEMP = PROJECT_ROOT / "temp"
SRC_DIR = PROJECT_ROOT / "v16R1" / "src"
MAKEFILE = SRC_DIR / "makefile"
IS_WINDOWS = os.name == "nt" or sys.platform.startswith("win")
PLUGIN_EXT = ".dll" if IS_WINDOWS else ".so"
EXE_EXT = ".exe" if IS_WINDOWS else ""
if IS_WINDOWS and shutil.which("mingw32-make") and not shutil.which("make"):
    MAKE_CMD = "mingw32-make"
else:
    MAKE_CMD = "make"
def _exe(name: str) -> str:
    return name + EXE_EXT if not name.endswith(EXE_EXT) and EXE_EXT else name
def _nproc() -> str:
    if IS_WINDOWS:
        try:
            return str(int(os.environ.get("NUMBER_OF_PROCESSORS", "4")))
        except ValueError:
            return "4"
    try:
        import multiprocessing
        return str(multiprocessing.cpu_count())
    except Exception:
        return "4"
SUITE_SOURCE = SRC_DIR / "tests" / "mpe_suite_main.c"
LEGACY_TARGET = re.compile(r"^[ \t]*build_([A-Za-z0-9_]+):\s+tests/([A-Za-z0-9_]+\.c)(?:\s|$)", re.M)
SUITE_ENTRY = re.compile(r'^\s*\{"([a-z0-9_]+)",\s*[^,]+,\s*([01])\},\s*$', re.M)
SUITE_RESULT = re.compile(r"^\s+\[(PASS|FAIL)\]\s+([a-z0-9_]+)\s+\(checks failed: (\d+)\)\s*$", re.M)
SUITE_RUNNING = re.compile(r"\s*Running ([A-Za-z0-9_]+)\.\.\.\s*")

# DESPOT-2026-09-29: a bare "[FAIL]" line in a binary's stdout means the binary
# detected a real assertion failure. Exit code alone misses these: some legacy
# and paranoia binaries print [FAIL] and still exit 0 (e.g. a void helper that
# prints but never sets the failure flag). Scanned for every non-sanitizer run.
_FAIL_MARKER_RE = re.compile(r"^\s*\[FAIL\]", re.MULTILINE)
TUI_HEADER = re.compile(r"^### MPE-TUI snapshot tick=(\d+) time=([^ ]+) dt=([^ ]+) bodies=(\d+) result=(PASS|FAIL)\s*$", re.M)
NONFINITE_WORD = re.compile(r"(?<![A-Za-z])(?:nan|[+-]?inf(?:inity)?)(?![A-Za-z])", re.I)


@dataclass
class Result:
    name: str
    suite: str
    kind: str = "test"
    severity: str = "gate"
    status: str = "PASS"
    duration_s: float = 0.0
    return_code: int | None = 0
    log: str = ""
    detail: str = ""

    @property
    def blocking(self) -> bool:
        return self.severity == "gate" and self.status == "FAIL"


# Floor on the number of canonical suite entries. See discover_suite_entries.
# DESPOT-2026-09-29: the full suite is re-run under each of these, so a
# physics property must hold across the spread rather than at one point.
MPE_TEST_REGIMES = ("default", "light", "heavy", "brittle", "sticky")

# DESPOT-2026-10-03: RAISED 42 -> 44, AND THE FLOOR IS NOW EXACT.
# DESPOT-2026-10-13: header docstring said 44 while the floor was 45 —
# the same drift class (docs quoting a different total than code enforces).
# Fixed here; the floor comment below is the authority, not the docstring.
#
# The floor existed to stop coverage being deleted silently, but it sat BELOW
# the real registry size, so it was blind for the two newest gates: deleting
# `mass_properties` and `reference_math` from mpe_registry[] together with
# their make targets kept every stated contract green while the readme, the
# makefile help text and this file all went on quoting different totals. That
# is the exact failure the floor was added to prevent, reproduced anyway.
#
# 46 = 44 blocking (physics) + 2 informational (diagnostic).
#   36 pre-existing + 3 metamorphic (meta_rotation, meta_convergence,
#   meta_config_wiring) + mouse_look_axes + keydrive_axes +
#   body_materials_live + sleep_settle + mass_properties + reference_math +
#   diag_naming
# meta_sleep was written and withdrawn, so the floor only ever moves by
# deliberate addition, and this comment says so rather than being quietly
# edited. History: 41 -> 42 (2026-10-01, sleep_settle) -> 44 (2026-10-03)
# -> 45 (2026-10-09, diag_naming: every rejection names its own source/code/call
# site, and an attach hook with side effects must run exactly once)
# -> 46 (2026-10-14, keydrive_axes: G V B N C M keyboard-drive convention).
# -> 47 (2026-10-30, nuf_mass_composite: NUF stage-0, v16S charter
# docs/NON_UNIFORM_BODY.md WP0 — mass/COM/inertia composition against
# independent closed forms; the measuring sticks land before the body
# contract they certify).
# -> 48 (2026-10-30, nuf_pendulum_physical: WP1 step 1.1 pre-change probe —
# compound pendulum period vs the I_com + M*d^2 closed form on the
# unmodified engine; gates the contract the composite must inherit).
# -> 49 (2026-10-31, mig_composite_stub: WP1 1.4 stub gate, the first
# engine-touching MIG landing — composed mass + full authored inertia
# tensor on a sphere-backed body, parts recorded as dead weight until
# WP2; zero-clamp pre-validation discipline).
# -> 50 (2026-11-01, mig_composite_pool: WP2 2.1 gate — composite type +
# per-world part pool (contiguous slices, per-body indices, inactive slots,
# P2 cap 16 counted once, clear compaction, write-on-success bad inputs)).
# -> 51 (2026-11-01, mig_composite_world: WP2 2.2 gate — world API completes
# the composite: whole-assembly validation, stored-slice composition under
# the cap, COM-framed pool slices, effective per-part kg, and the
# composed-inertia guard through static/kinematic/sanitize/wake).
# -> 52 (2026-11-01, mig_composite_broadphase: WP2 2.3 gate — the authored
# covering sphere as the scalar bound plus the per-part COM-symmetric AABB
# hull (body rotation × part-local rotation, inactive-part scalar fallback)).
# -> 53 (2026-11-01, mig_composite_narrowphase: WP2 2.4/2.5 gate — one
# manifold per colliding part pair through thread-local ghost views, parent
# identities with per-contact part stamps, part-local orientation through the
# AABB prefilter and primitive path, part-scoped warm-start keys, and the
# plugin ABI 1->2 range acceptance).
# -> 54 (2026-11-08, mig_floor_ccd_composite: WP2 2.6 gate — per-part floor
# manifolds over the infinite plane (parent identity, part stamps) and the
# floor CCD lowest-point scan over the part pool: a tumbling L clamps before
# tunneling at canonical dt and landing does not pump upward).
# -> 57 (2026-11-09, WP2 2.8 gates — mig_composite_stack: ten primitives vs
# one 10-part composite, same mass/materials, both settle asleep with top
# blocks within the 5 cm documented band; mig_pendulum_com_offset: off-COM
# composite bob vs the parallel-axis closed form inside the 1.5% house band
# (the mass contract certified end-to-end through the solver);
# mig_determinism_twins: composite scene, 600-tick bitwise twins; charter
# §4.5's MPE_THREADS 1/4/8 matrix is verified by three env-var runs of this
# gate at landing, since the worker pool is process-lazy).
# -> 58 (2026-11-10, composite_roundtrip: WP3 gate — weld sphere+cube,
# author state, save, reload, assert recomposed truth and preserved ids,
# then a SECOND save/load cycle proves the rebuilt body re-persists;
# format v201 with a dedicated composite section after revolutes).
# -> 59 (2026-11-10, mig_boundary_rotated_part: audit gate — the
# world-edge safety net's composite extrema conjugate the world axis by
# the part's OWN local_orientation, not just the body's; a cylinder
# posed axle-along-+Y used to read its half-length as its radius and
# sink 0.7 m under the net; NULL-world legacy projection pinned).
# -> 60 (2026-11-10, mig_spec_roundtrip: WP4 4.2 gate — the frozen
# grammar reader parses a spec, emits canonical normalized text, re-parses
# it, and requires byte-identical output; plus a reject-code battery for
# malformed inputs (write-on-success: nothing enters the spec store on
# a reject)).
# -> 61 (2026-11-10, mig_editor_roundtrip: WP4 4.5 gate — build a spec
# as the editor would assemble it, emit normalized text, save to disk,
# load back, require byte-identical output; then compose bodies from the
# in-memory and re-loaded specs through physics_world_add_composite and
# require bitwise identity; re-run WP2 physics checks (mass, COM, bound,
# per-part materials from file) on the editor-created body. Pins
# "editor and terminal create the same objects through the same parser".)
# -> 62-65 (2026-11-11, two moves): (a) the WP6 6.2 amendment consolidated
# the floor 46 -> 61 to name the MIG build-plan gates (WP1-WP5, entries
# 47-61 above) that had landed while this narration was not extended —
# the exact quiet-drift class this block exists to prevent, repaid here;
# (b) WP2.5 convex hulls (P3 ruling: in scope, incremental) added four
# gates — mig_hull_point_collection (2.5.1, point-set discipline:
# capacity/garbage rejection, box/tetra builders), mig_hull_2d_proof
# (2.5.2, Green's-theorem polygon integrals vs closed forms),
# mig_hull_mass_props (2.5.3, divergence-theorem mass properties vs
# closed forms), mig_hull_sat_pairs (2.5.4, SAT boolean + MTD reference
# pairs for hull-vs-box and hull-vs-sphere); the hardening pass then
# extended those gates with scale-robustness pins without new entries.
# (c) WP2.6 opens — the hull shape catalog (2.6.1) adds mig_hull_shape_
# catalog: exact prism/pyramid/icosahedron point sets + exposed face
# tables, closed-form oracles doubling as the mechanical winding proof.
# -> 66 (2026-11-12, WP2.6 2.6.1: mig_hull_shape_catalog above).
# (d) 2.6.4 adds mig_hull_sat_hulls: generic hull-vs-hull SAT (boolean +
# MTD), transcribed from the side study's pp_sat.c; the study's
# hand-derived scenario oracles (prism stack, off-mirror-plane prism vs
# box, pyramid-vs-floor, apex-to-apex side-face win, 1e200 ceiling pin)
# plus a hull-box depth-parity cross-pin and the engine-consistent
# refusal battery (bad_count/bad_index/bad_point).
# (e) 2.6.5 adds mig_hull_spawn: hull BODIES + spawn consumption —
# object_hull on per-world mesh pools, contacts gated on composite.hull
# (spawning is not), mesh-props spawn consistency (prism I(1.5,1.5,1.0),
# r = √(7/3), 6v/8f pool slice), flag-0 ghost behaviour (both registry
# orders refuse + count, sphere rests while the ghost falls through —
# the safety net is off for that scenario per the f10/f11 precedent),
# flag-1 prism floor rest at the inradius √3/3 with the 4-corner
# AB-face manifold, sphere bounce off the pyr4 apex, hull-hull MTD 0.1
# in both registry orders + drop-from-6 smoke; engine side also gave
# boundary.c exact hull extrema (the covering-sphere rest class, same
# failure the 2.8 composite fix removed) and the mass-pair inverse in
# add_hull. Regime-robust: e = ½ and the heavier base twin are pinned
# in-scenario (light/brittle/heavy gravity×restitution rewrites).
# (f) 2.6.3 adds mig_hull_ellipsoid: the UV ellipsoid (12×8, 86v/168f,
# exact algebraic ring/longitude literals — no trig in ENGINE coords)
# -> 69 (2026-11-12, WP2.6 2.6.3: mig_hull_ellipsoid above). Band-sum
# mass properties vs libm-trig truth, the affine-covariance law for
# scaled semi-axes, the spheroid spawn stamps (equatorial/polar
# diameters a=b=s/2, c=h/2), SAT MTD pins where the faceted-sphere
# lesson is machine-pinned: the min-overlap axis is a band FACE normal
# (depth = 0.1·n_y for the unit pair at 1.9ŷ, 0.1·u_z for the prolate
# pair at 2.9ẑ), cross-checked against an independent brute force over
# the SAT's own axis set — never the naive "translation axis" reading.
# DESPOT-2026-11-13: WP4 4.6 added gate 71 `cad_editor_model` (the miniature
# CAD editor's design model: typed adds + refusal battery, transforms with
# the left-composition pin, mig_bridge build seam ≡ direct compose with the
# gap preserved, frozen-spec-grammar persistence round trip, ASCII plan
# view), so the floor followed the registry 70 -> 71.
# DESPOT-2026-11-14: WP4 4.6b added gate 72 `cad_view_math` (the CAD
# window's view math: orbit-camera basis, perspective unprojection, ray
# picking vs sphere/box/cylinder with part-local orientation, work-plane
# drag projection — gated headless while the window TU itself is GUI-only
# and suite-unlinked), so the floor follows the registry 71 -> 72. Loud
# edit, one gate per raise.
MIN_SUITE_ENTRIES = 72
# DESPOT-2026-10-01: pin per-suite floors so deleting a legacy/paranoia target
# + its make target together cannot shrink the headline silently (the 220->204
# drift). Canonical floor above; legacy 30 + paranoia 15 pinned here.
MIN_LEGACY_ENTRIES = 30
MIN_PARANOIA_ENTRIES = 15


def discover_suite_entries(source: str) -> list[tuple[str, bool]]:
    """Read the single authoritative C registry and retain diag classification."""
    entries = [(name, diag == "1") for name, diag in SUITE_ENTRY.findall(source)]
    names = [name for name, _ in entries]
    if not entries or len(names) != len(set(names)):
        raise ValueError("canonical C suite registry is empty or has duplicate names")
    # DESPOT-2026-09-29: pin a floor on the discovered count. Without it, a
    # registry entry and its make target can be deleted together and EVERY
    # headline count shrinks silently -- which is how the documented "220/220"
    # drifted to 204 with no failure anywhere. Deleting coverage is now a loud
    # edit to this constant rather than an invisible one.
    if len(entries) < MIN_SUITE_ENTRIES:
        raise ValueError(
            f"canonical C suite registry has {len(entries)} entries, below the "
            f"pinned floor of {MIN_SUITE_ENTRIES}. If this is a deliberate "
            f"removal, lower MIN_SUITE_ENTRIES and say why in the commit."
        )
    return entries


def discover_make_targets(makefile: str) -> tuple[list[str], list[str]]:
    """Find build-only test targets directly from their source prerequisites."""
    targets = [name for name, _source in LEGACY_TARGET.findall(makefile)]
    if len(targets) != len(set(targets)):
        raise ValueError("duplicate build-only test target in makefile")
    legacy = sorted(name for name in targets if not name.startswith("paranoia_"))
    paranoia = sorted(name for name in targets if name.startswith("paranoia_"))
    if not legacy or not paranoia:
        raise ValueError("makefile test target discovery found an empty group")
    if len(legacy) < MIN_LEGACY_ENTRIES:
        raise ValueError(
            f"legacy suite has {len(legacy)} targets, below floor {MIN_LEGACY_ENTRIES}"
        )
    if len(paranoia) < MIN_PARANOIA_ENTRIES:
        raise ValueError(
            f"paranoia suite has {len(paranoia)} targets, below floor {MIN_PARANOIA_ENTRIES}"
        )
    return legacy, paranoia


def parse_suite_output(output: str, expected: Sequence[tuple[str, bool]]) -> list[tuple[str, str, int]]:
    """Require one result line per registered test; missing output is a failure."""
    rows = [(status, name, int(failures)) for status, name, failures in SUITE_RESULT.findall(output)]
    got = [name for _status, name, _failures in rows]
    want = [name for name, _diag in expected]
    if len(got) != len(set(got)):
        raise ValueError("canonical suite emitted duplicate test result lines")
    if set(got) != set(want):
        missing = sorted(set(want) - set(got))
        unexpected = sorted(set(got) - set(want))
        raise ValueError(f"canonical suite result mismatch; missing={missing}, unexpected={unexpected}")
    return rows


def parse_mfs_summary(output: str) -> tuple[int, int, int]:
    match = re.search(r"FTC RESULT: gated pass=(\d+) fail=(\d+) info-diags=(\d+)", output)
    if not match:
        raise ValueError("MFS runner did not emit its gated/info summary")
    return tuple(map(int, match.groups()))


def parse_skip_xfail(output: str) -> tuple[list[tuple[str, str]], list[str]]:
    """Surface self-skip and expected-failure markers hidden inside suite output.

    C cases such as loader_lifecycle/ftc_ecosystem print `[SKIP] ...` and
    return zero checks-failed, so their `[PASS]` line looks green while the
    coverage never ran. MFS robotics cases print `[XFAIL] ...` for loud,
    ticketed, expected failures. Returns ([(test, message)], [message]):
    skips are attributed to the most recent `Running <name>...` header
    (`unknown` when no header precedes them).
    """
    skips: list[tuple[str, str]] = []
    xfails: list[str] = []
    current = "unknown"
    for line in output.splitlines():
        running = SUITE_RUNNING.fullmatch(line)
        if running:
            current = running.group(1)
            continue
        stripped = line.strip()
        if stripped.startswith("[SKIP]"):
            skips.append((current, stripped[len("[SKIP]"):].strip()))
        elif stripped.startswith("[XFAIL]"):
            xfails.append(stripped)
    return skips, xfails


def validate_tui_file(path: Path) -> tuple[bool, str]:
    if not path.is_file() or path.stat().st_size == 0:
        return False, "snapshot artifact missing or empty"
    content = path.read_text(encoding="utf-8", errors="replace")
    headers = TUI_HEADER.findall(content)
    if not headers:
        return False, "no machine-readable snapshot header"
    bad = [row for row in headers if row[4] != "PASS"]
    if bad:
        return False, f"snapshot reported {len(bad)} failing frame(s)"
    if NONFINITE_WORD.search(content):
        return False, "snapshot contains NaN or infinity"
    for row in headers:
        try:
            float(row[1])
            float(row[2])
            int(row[3])
        except ValueError:
            return False, "snapshot header has malformed numeric fields"
    # DESPOT-2026-10-04: the [pairs] section is truncated at scale (first 96
    # bodies scanned, 64 pairs shown). A stress dump that never examines
    # bodies 97+ still gated green. Require full-scan coverage except for
    # the stress scene, where truncation is declared and diff-scoped.
    if "stress" not in path.name:
        for match in re.finditer(r"^\[pairs\].*?scan=(\d+)/(\d+)\s*$", content, re.M):
            scanned, total = int(match.group(1)), int(match.group(2))
            if scanned != total:
                return False, f"snapshot pair scan truncated ({scanned}/{total}); only stress may truncate"
    return True, f"{len(headers)} finite PASS frame(s)"


def result_counts(results: Iterable[Result]) -> dict[str, int]:
    rows = list(results)
    return {
        "total": len(rows),
        "passed": sum(r.status == "PASS" for r in rows),
        "failed": sum(r.status == "FAIL" for r in rows),
        "skipped": sum(r.status == "SKIP" for r in rows),
        "xfailed": sum(r.status == "XFAIL" for r in rows),
        "informational": sum(r.severity == "info" for r in rows),
        "blocking_failures": sum(r.blocking for r in rows),
    }


def write_reports(run_dir: Path, metadata: dict, results: Sequence[Result]) -> None:
    counts = result_counts(results)
    report = {**metadata, "counts": counts, "results": [asdict(r) for r in results]}
    (run_dir / "summary.json").write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    root = ET.Element("testsuites")
    by_suite: dict[str, list[Result]] = {}
    for result in results:
        by_suite.setdefault(result.suite, []).append(result)
    for suite_name, suite_results in sorted(by_suite.items()):
        suite = ET.SubElement(root, "testsuite", {
            "name": suite_name,
            "tests": str(len(suite_results)),
            "failures": str(sum(r.status == "FAIL" for r in suite_results)),
            "time": f"{sum(r.duration_s for r in suite_results):.6f}",
        })
        for result in suite_results:
            case = ET.SubElement(suite, "testcase", {
                "classname": result.suite,
                "name": result.name,
                "time": f"{result.duration_s:.6f}",
            })
            props = ET.SubElement(case, "properties")
            ET.SubElement(props, "property", {"name": "severity", "value": result.severity})
            ET.SubElement(props, "property", {"name": "kind", "value": result.kind})
            if result.status == "FAIL":
                failure = ET.SubElement(case, "failure", {
                    "message": result.detail or f"{result.name} failed",
                    "type": "TestFailure",
                })
                failure.text = f"return_code={result.return_code}; log={result.log}"
            elif result.status == "SKIP":
                ET.SubElement(case, "skipped", {"message": result.detail or "not selected"})
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(run_dir / "junit.xml", encoding="utf-8", xml_declaration=True)


class Runner:
    def __init__(self, profile: str, run_dir: Path, test_filter: str | None = None,
                 allow_skip: bool = False):
        self.profile = profile
        self.run_dir = run_dir
        self.test_filter = test_filter
        self.allow_skip = allow_skip
        self.results: list[Result] = []
        self.env = os.environ.copy()
        self.env.update({
            "TMPDIR": str(run_dir),
            "TMP": str(run_dir),
            "TEMP": str(run_dir),
            "MPE_GAMEPAD_DEVICE": "disabled",
        })
        self.env.pop("MAKEFLAGS", None)

    @staticmethod
    def sanitizer_env() -> dict[str, str]:
        return {
            "ASAN_OPTIONS": "detect_leaks=1:halt_on_error=1",
            "UBSAN_OPTIONS": "halt_on_error=1:print_stacktrace=1",
        }

    @staticmethod
    def sanitizer_cflags() -> str:
        return "$(BASE_CFLAGS) -O1 -fno-omit-frame-pointer -fsanitize=address,undefined"

    def add(self, name: str, suite: str, status: str, *, kind: str = "test", severity: str = "gate",
            duration: float = 0.0, return_code: int | None = 0, log: str = "", detail: str = "") -> Result:
        row = Result(name, suite, kind, severity, status, duration, return_code, log, detail)
        self.results.append(row)
        badge = "INFO" if severity == "info" and status == "PASS" else status
        print(f"  [{badge}] {name} ({duration:.2f}s)")
        if status == "FAIL" and detail:
            print(f"    {detail}")
        return row

    def command(self, name: str, suite: str, command: Sequence[str], *, cwd: Path = PROJECT_ROOT,
                timeout: int = 600, extra_env: dict[str, str] | None = None,
                kind: str = "phase") -> tuple[Result, str]:
        safe_name = re.sub(r"[^A-Za-z0-9_.-]", "_", name)
        log_path = self.run_dir / f"{safe_name}.log"
        env = self.env.copy()
        if extra_env:
            env.update(extra_env)
        started = time.monotonic()
        popen_kwargs: dict = dict(cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if not IS_WINDOWS:
            popen_kwargs["start_new_session"] = True
        else:
            popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        try:
            proc = subprocess.Popen(
                list(command), **popen_kwargs,
            )
        except OSError as error:
            duration = time.monotonic() - started
            output = f"failed to start command: {error}\n"
            log_path.write_text(output, encoding="utf-8")
            row = self.add(name, suite, "FAIL", kind=kind, duration=duration, return_code=None,
                           log=str(log_path.relative_to(PROJECT_ROOT)), detail=output.strip())
            return row, output
        timed_out = False
        try:
            raw, _ = proc.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
            try:
                if IS_WINDOWS:
                    proc.terminate()
                else:
                    os.killpg(proc.pid, signal.SIGTERM)
            except (ProcessLookupError, OSError):
                pass
            try:
                raw, _ = proc.communicate(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    if IS_WINDOWS:
                        proc.kill()
                    else:
                        os.killpg(proc.pid, signal.SIGKILL)
                except (ProcessLookupError, OSError):
                    pass
                raw, _ = proc.communicate()
        duration = time.monotonic() - started
        output = (raw or b"").decode("utf-8", "replace")
        log_path.write_text(output, encoding="utf-8")
        status = "FAIL" if timed_out or proc.returncode != 0 else "PASS"
        detail = f"timed out after {timeout}s" if timed_out else (f"exit code {proc.returncode}" if proc.returncode else "")
        row = self.add(name, suite, status, kind=kind, duration=duration, return_code=proc.returncode,
                       log=str(log_path.relative_to(PROJECT_ROOT)), detail=detail)
        return row, output

    def python_contracts(self) -> bool:
        print("\n--- Test runner contract tests ---")
        row, _ = self.command(
            "runner-contracts", "harness", [sys.executable, "-m", "unittest", "discover", "-s", "tools/tests", "-p", "test_*.py", "-v"],
            timeout=120,
        )
        return row.status == "PASS"

    def source_registries(self) -> tuple[list[tuple[str, bool]], list[str], list[str]]:
        suite_entries = discover_suite_entries(SUITE_SOURCE.read_text(encoding="utf-8"))
        legacy, paranoia = discover_make_targets(MAKEFILE.read_text(encoding="utf-8"))
        return suite_entries, legacy, paranoia

    def embedded_mfs_clean(self, name: str) -> bool:
        clean, _ = self.command(
            name, "sanitizers", [MAKE_CMD, "-C", "ecosystem/mfs", "clean"], cwd=SRC_DIR,
            timeout=120, kind="phase",
        )
        return clean.status == "PASS"

    def core_suite(self, entries: Sequence[tuple[str, bool]], *, sanitizer: bool = False) -> bool:
        name = "suite-v2-asan-ubsan" if sanitizer else "suite-v2-build"
        print(f"\n--- {'ASan + UBSan ' if sanitizer else ''}canonical C suite ---")
        if IS_WINDOWS and sanitizer:
            self.add(name, "sanitizers", "SKIP", kind="phase", detail="ASan/UBSan not supported on Windows MinGW; skipped")
            return True
        if sanitizer:
            # The embedded MFS bundle objects are shared with normal builds.
            # Clean them so every plugin object is really compiled with the
            # sanitizer flags (make does not track CFLAGS changes), and pair
            # this with embedded_mfs_clean() after the sanitizer suite.
            if not self.embedded_mfs_clean("suite-v2-sanitizer-mfs-clean"):
                return False
            build, _ = self.command(
                name, "sanitizers", [MAKE_CMD, "build_suite", f"CFLAGS={self.sanitizer_cflags()}"], cwd=SRC_DIR,
                timeout=900, kind="phase",
            )
            binary = SRC_DIR / _exe("test_mpe_suite")
        else:
            build, _ = self.command(name, "suite-v2", [MAKE_CMD, "build_suite"], cwd=SRC_DIR, timeout=900)
            binary = SRC_DIR / _exe("test_mpe_suite")
        if build.status != "PASS":
            return False

        list_result, listing = self.command(
            "suite-v2-list" if not sanitizer else "suite-v2-sanitizer-list", "suite-v2", [str(binary), "--list"],
            cwd=SRC_DIR, timeout=30,
        )
        if list_result.status != "PASS":
            return False
        listed: list[tuple[str, bool]] = []
        for line in listing.splitlines():
            m = re.fullmatch(r"\s+([a-z0-9_]+)(?:\s+\(diag\))?", line)
            if m:
                listed.append((m.group(1), "(diag)" in line))
        if listed != list(entries):
            self.add("suite-v2-registry", "suite-v2", "FAIL", kind="contract", return_code=None,
                     detail=f"binary registry differs from source registry: binary={listed!r}, source={list(entries)!r}")
            return False
        if self.test_filter:
            selected = [row for row in entries if row[0] == self.test_filter]
            if selected:
                cmd = [str(binary), self.test_filter]
                expected = selected
            else:
                return False
        else:
            cmd = [str(binary), "--all"]
            expected = entries
        run_name = "suite-v2-run" if not sanitizer else "suite-v2-sanitizer-run"
        run, output = self.command(
            run_name, "suite-v2" if not sanitizer else "sanitizers", cmd, cwd=SRC_DIR,
            timeout=900, extra_env=self.sanitizer_env() if sanitizer else None,
        )
        # DESPOT-2026-09-29: REGIME MATRIX.
        #
        # A single run of the suite is one point in configuration space. The
        # CONFIG-2026-09-29 defect -- the whole suite running with
        # solver_iterations=0, bias 0, slop 0 -- was green, and no amount of
        # rerunning it could ever have surfaced that, because every run was the
        # same wrong point. Running the FULL suite across perturbed
        # configurations turns a number into a function of parameters, and a
        # property that holds at one setting and not another is exactly the
        # kind of thing a golden value cannot see.
        #
        # The matrix immediately earned its place: the very first run found a
        # test that passed in four regimes and failed in the fifth.
        if not sanitizer and not self.test_filter:
            # DESPOT-2026-10-04: run regimes to COMPLETION (collect the
            # conjunction at the end) instead of early-returning on the first
            # failing regime — an early return hides whether the other
            # regimes also fail, halving the diagnostic value.
            regimes_ok = True
            for regime in MPE_TEST_REGIMES:
                reg_run, reg_out = self.command(
                    f"suite-v2-regime-{regime}", "suite-v2", cmd, cwd=SRC_DIR,
                    timeout=1200, extra_env={"MPE_TEST_REGIME": regime},
                )
                reg_ok = True
                try:
                    reg_rows = parse_suite_output(reg_out, entries)
                except ValueError as error:
                    self.add(f"suite-v2-regime-{regime}-output", "suite-v2", "FAIL",
                             kind="contract", return_code=None, detail=str(error), log=reg_run.log)
                    regimes_ok = False
                    continue
                for status, case, failures in reg_rows:
                    if not (status == "PASS" and failures == 0):
                        reg_ok = False
                        self.add(f"regime-{regime}/{case}", "suite-v2", "FAIL",
                                 kind="regime", return_code=reg_run.return_code, log=reg_run.log,
                                 detail=f"passes in other regimes but fails under MPE_TEST_REGIME={regime}")
                self.add(f"suite-v2-regime-{regime}", "suite-v2",
                         "PASS" if reg_ok else "FAIL", kind="regime", log=reg_run.log,
                         detail=f"full suite under MPE_TEST_REGIME={regime}")
                regimes_ok = regimes_ok and reg_ok
            if not regimes_ok:
                return False
        try:
            rows = parse_suite_output(output, expected)
        except ValueError as error:
            self.add("suite-v2-output-contract", "suite-v2", "FAIL", kind="contract", return_code=None,
                     detail=str(error), log=run.log)
            return False
        diag = dict(expected)
        for status, case, failures in rows:
            ok = status == "PASS" and failures == 0
            self.add(case if not sanitizer else f"asan-ubsan/{case}", "suite-v2" if not sanitizer else "sanitizers",
                     "PASS" if ok else "FAIL", severity="info" if diag[case] else "gate",
                     duration=0.0, return_code=0 if ok else 1, log=run.log,
                     detail="C suite reported a failed assertion" if not ok else "")
        summary_match = re.search(r"Total:\s+(\d+)\s+\|\s+Blocking failures:\s+(\d+)", output)
        if not self.test_filter and (not summary_match or int(summary_match.group(1)) != len(entries) or int(summary_match.group(2)) != 0):
            self.add("suite-v2-summary-contract", "suite-v2", "FAIL", kind="contract", return_code=None,
                     detail="suite summary missing, count mismatched, or has blocking failures", log=run.log)
            return False
        report_suite = "sanitizers" if sanitizer else "suite-v2"
        # SKIP/XFAIL markers never appear in [PASS]/[FAIL] lines: a case can
        # report green while its coverage never ran ([SKIP]) or while a
        # known frontier failed loudly ([XFAIL]). Surface both so a
        # 220/220-style summary cannot hide them. Skips fail the strict
        # contract unless --allow-skip; xfails are visible but non-blocking.
        skips, xfails = parse_skip_xfail(output)
        for test, message in skips:
            self.add(f"skip/{test}", report_suite, "SKIP", kind="skip-marker", severity="skip",
                     log=run.log, detail=message or "test skipped its own coverage")
        if xfails:
            shown = "; ".join(xfails[:5])
            if len(xfails) > 5:
                shown += f"; ... (+{len(xfails) - 5} more)"
            self.add("xfail-markers", report_suite, "XFAIL", kind="xfail-marker", severity="info",
                     log=run.log, detail=f"{len(xfails)} expected-failure marker(s): {shown}")
        okay = run.status == "PASS" and all(status == "PASS" and failures == 0 for status, _case, failures in rows)
        if skips and not self.allow_skip:
            self.add("suite-v2-skip-contract", report_suite, "FAIL", kind="contract", return_code=None,
                     log=run.log,
                     detail=f"{len(skips)} test(s) self-skipped "
                            f"({', '.join(sorted({t for t, _ in skips}))}); "
                            f"strict contract requires --allow-skip to accept skips")
            okay = False
        return okay

    def build_and_run_targets(self, names: Sequence[str], suite: str, *, sanitizer: bool = False) -> bool:
        if self.test_filter:
            names = [self.test_filter] if self.test_filter in names else []
        if not names:
            return False
        targets = [f"build_{name}" for name in names]
        report_suite = "sanitizers" if sanitizer else suite
        prefix = "asan-ubsan/" if sanitizer else ""
        print(f"\n--- Build {len(targets)} {'ASan + UBSan ' if sanitizer else ''}{suite} targets ---")
        command = [MAKE_CMD, f"-j{_nproc()}", *targets]
        if sanitizer:
            command.append(f"CFLAGS={self.sanitizer_cflags()}")
        build, _ = self.command(f"{prefix}{suite}-build", report_suite, command, cwd=SRC_DIR,
                                timeout=max(900, len(targets) * 45))
        okay = build.status == "PASS"
        if not okay:
            return False
        print(f"\n--- Run {len(names)} {'ASan + UBSan ' if sanitizer else ''}{suite} cases in isolated processes ---")
        for name in names:
            binary = SRC_DIR / _exe(f"test_{name}")
            row, output = self.command(f"{prefix}{suite}-{name}", report_suite, [str(binary)], cwd=SRC_DIR,
                                       timeout=120, extra_env=self.sanitizer_env() if sanitizer else None)
            if sanitizer and ("ERROR: AddressSanitizer" in output or "runtime error:" in output):
                row.status = "FAIL"
                row.detail = "sanitizer reported an error"
            # DESPOT-2026-09-29: exit code alone is not sufficient. Legacy and
            # paranoia binaries print "[FAIL] ..." for real assertion failures
            # and can still exit 0 -- paranoia_freeflight_exact.c is a worked
            # example: its check_finite() prints [FAIL] on a non-finite vector
            # but never sets the failure flag, so main() returns 0. That test
            # also cannot be caught by a tolerance check, because with a fully
            # NaN body every `fabsf(NaN - x) > tol` is false, so all of its
            # gates pass vacuously. Scanning the output closes that class of
            # false green for every binary, not just this one.
            if row.status == "PASS" and _FAIL_MARKER_RE.search(output):
                row.status = "FAIL"
                row.detail = "binary printed a [FAIL] marker but exited 0"
            okay = okay and row.status == "PASS"
        return okay

    def mfs(self, *, sanitizer: bool = False) -> bool:
        if IS_WINDOWS and sanitizer:
            self.add("asan-ubsan-mfs-suite", "sanitizers", "SKIP", kind="phase", detail="ASan/UBSan not supported on Windows; skipped")
            return True
        print(f"\n--- {'ASan + UBSan ' if sanitizer else ''}MFS robotics tests ---")
        out = self.run_dir / ("mfs-sanitizers" if sanitizer else "mfs")
        out.mkdir(parents=True, exist_ok=True)
        _mfs_cmd = ["bash", "./build_tests.sh"] if IS_WINDOWS and shutil.which("bash") else (["sh", "./build_tests.sh"] if IS_WINDOWS else ["./build_tests.sh"])
        result, output = self.command(
            "asan-ubsan-mfs-suite" if sanitizer else "mfs-suite", "sanitizers" if sanitizer else "mfs",
            _mfs_cmd, cwd=SRC_DIR / "ecosystem" / "mfs", timeout=1500,
            extra_env={"OUTDIR": str(out), **({
                "MFS_TEST_CFLAGS": "-O1 -fno-omit-frame-pointer -fsanitize=address,undefined",
                "MFS_ASAN_HOTLOAD_ODR_SUPPRESS": "1",
                **self.sanitizer_env(),
            } if sanitizer else {})},
        )
        try:
            gated_pass, gated_fail, info = parse_mfs_summary(output)
            if gated_pass + gated_fail == 0:
                raise ValueError("MFS suite reported no gated checks")
            if gated_fail:
                raise ValueError(f"MFS suite reports {gated_fail} gated failures")
        except ValueError as error:
            self.add("mfs-summary-contract", "mfs", "FAIL", kind="contract", return_code=None,
                     log=result.log, detail=str(error))
            return False
        rows = re.findall(r"^\[(PASS|BUILD-OK|INFO)\]\s+(.+?)(?:\s+\(diagnostic, ungated\))?$", output, re.M)
        # DESPOT-2026-09-29: MFS [XFAIL] markers were being discarded. The
        # MFS suite prints loud expected-failure markers (MFS-STRAFE-F2,
        # MOTOR-III) but parse_skip_xfail was only ever called on the suite-v2
        # stage, so every one of them vanished before the summary. A 206/206
        # line could therefore hide a known-red frontier with no trace -- the
        # exact false-green shape this runner exists to prevent. Surface them
        # here too: visible, counted, non-blocking.
        # The per-case markers live in the suite's own run log, not in the
        # captured stdout (build_tests.sh redirects the suite to
        # mfs_suite.run.log so it can be kept as an artifact), so the text to
        # scan is the log contents.
        _mfs_text = output
        for _lp in sorted(out.glob("*.run.log")):
            try:
                _mfs_text += "\n" + _lp.read_text(encoding="utf-8", errors="replace")
            except OSError:
                continue
        _mfs_skips, _mfs_xfails = parse_skip_xfail(_mfs_text)
        for _test, _message in _mfs_skips:
            self.add(f"mfs-skip/{_test}", "mfs", "SKIP", kind="skip-marker", severity="skip",
                     log=result.log, detail=_message or "MFS case self-skipped its coverage")
        # DESPOT-2026-10-12 P4: MFS SKIPs were always green. Suite-v2 fails the
        # strict contract on any self-skip unless --allow-skip; MFS must match,
        # or a CWD-dependent [SKIP] (e.g. loader_lifecycle off-SRC_DIR) hides
        # missing coverage inside a green line — the 220->204 drift class.
        if _mfs_skips and not self.allow_skip:
            self.add("mfs-skip-contract", "mfs", "FAIL", kind="contract", return_code=None,
                     log=result.log,
                     detail=f"{len(_mfs_skips)} MFS case(s) self-skipped "
                            f"({', '.join(sorted({t for t, _ in _mfs_skips}))}); "
                            f"strict contract requires --allow-skip to accept skips")
            return False
        if _mfs_xfails:
            _shown = "; ".join(_mfs_xfails[:5])
            if len(_mfs_xfails) > 5:
                _shown += f"; ... (+{len(_mfs_xfails) - 5} more)"
            self.add("mfs-xfail-markers", "mfs", "XFAIL", kind="xfail-marker", severity="info",
                     log=result.log,
                     detail=f"{len(_mfs_xfails)} expected-failure marker(s): {_shown}")
        sanitizer_error = False
        if sanitizer:
            for log_path in out.glob("*.run.log"):
                run_text = log_path.read_text(encoding="utf-8", errors="replace")
                if "ERROR: AddressSanitizer" in run_text or "runtime error:" in run_text:
                    sanitizer_error = True
                    self.add(f"asan-ubsan/{log_path.stem}", "sanitizers", "FAIL", kind="sanitizer",
                             return_code=1, log=str(log_path.relative_to(PROJECT_ROOT)),
                             detail="sanitizer reported an error")
        for status, case in rows:
            self.add(("asan-ubsan/" if sanitizer else "") + case,
                     "sanitizers" if sanitizer else "mfs", "PASS", severity="info" if status == "INFO" else "gate",
                     log=result.log, detail="informational diagnostic")
        # DESPOT-2026-10-04: duplicate MFS case names were never checked
        # (suite-v2 discovery raises on dupes; MFS did not), so a repeated
        # case could inflate the gated count while hiding a missing one.
        _mfs_names = [case for _, case in rows]
        if len(set(_mfs_names)) != len(_mfs_names):
            _dupes = sorted({n for n in _mfs_names if _mfs_names.count(n) > 1})
            self.add("mfs-duplicate-contract", "mfs", "FAIL", kind="contract", return_code=None, log=result.log,
                     detail=f"duplicate MFS case names: {_dupes!r}")
            return False
        if len([1 for status, _ in rows if status in ("PASS", "BUILD-OK")]) != gated_pass:
            self.add("mfs-count-contract", "mfs", "FAIL", kind="contract", return_code=None, log=result.log,
                     detail="per-case gated output does not match summary count")
            return False
        if len([1 for status, _ in rows if status == "INFO"]) != info:
            self.add("mfs-info-count-contract", "mfs", "FAIL", kind="contract", return_code=None, log=result.log,
                     detail="per-case informational output does not match summary count")
            return False
        return result.status == "PASS" and not sanitizer_error

    def potatoworld(self) -> bool:
        """PotatoWorld voxel ecosystem: core + loader headless tests.

        Runs the bundle's own `make test` (97+ core checks, 159 loader
        checks). This gate exists because the ecosystem hooks into the
        primary world tick — before this wiring, a green quick/full run
        said nothing about PotatoWorld at all, which is how the
        invisible-walls regression (voxel collision live while the
        first-person view was inactive) shipped unnoticed. The core
        binary also carries the view-inactive regression case."""
        print("\n--- PotatoWorld voxel ecosystem tests ---")
        result, output = self.command(
            "potatoworld-tests", "potatoworld",
            [MAKE_CMD, "-C", "ecosystem/potatoworld", "test"],
            cwd=SRC_DIR, timeout=900)
        okay = result.status == "PASS"
        for label, pattern in (
            ("potatoworld-core", r"potatoworld core test: (\d+) checks, 0 failure\(s\)"),
            ("potatoworld-loader", r"potatoworld loader test: (\d+) checks, 0 failure\(s\)"),
        ):
            match = re.search(pattern, output)
            if not match:
                self.add(f"{label}-summary-contract", "potatoworld", "FAIL", kind="contract",
                         return_code=None, log=result.log,
                         detail=f"{label} suite did not report a clean summary")
                okay = False
            else:
                self.add(label, "potatoworld", "PASS", severity="info", log=result.log,
                         detail=f"{match.group(1)} checks green")
        return okay

    def tui(self, *, sanitizer: bool = False) -> bool:
        if IS_WINDOWS and sanitizer:
            self.add("asan-ubsan-tui-smoke", "sanitizers", "SKIP", kind="phase", detail="ASan/UBSan not supported on Windows; skipped")
            return True
        print(f"\n--- {'ASan + UBSan ' if sanitizer else ''}TUI headless snapshot tests ---")
        smoke_dir = self.run_dir / ("tui-sanitizers" if sanitizer else "tui")
        smoke_dir.mkdir(parents=True, exist_ok=True)
        command = [MAKE_CMD, "tui-smoke", f"TUI_OUT={smoke_dir}"]
        if sanitizer:
            command.append(f"CFLAGS={self.sanitizer_cflags()}")
        result, _ = self.command("asan-ubsan-tui-smoke" if sanitizer else "tui-smoke-build-run",
                                 "sanitizers" if sanitizer else "tui", command, cwd=SRC_DIR, timeout=900,
                                 extra_env=self.sanitizer_env() if sanitizer else None)
        expected = [
            "demo_snapshot.log", "demo_stream.log", "tower.log", "pendulum.log", "springlab.log",
            "f10.log", "stress.log", "ccd.log", "demo_hash.log",
        ]
        okay = result.status == "PASS"
        for file_name in expected:
            valid, detail = validate_tui_file(smoke_dir / file_name)
            self.add(("asan-ubsan/" if sanitizer else "") + f"snapshot/{file_name}",
                     "sanitizers" if sanitizer else "tui", "PASS" if valid else "FAIL", kind="artifact-check",
                     return_code=0 if valid else 1, log=str((smoke_dir / file_name).relative_to(PROJECT_ROOT))
                     if (smoke_dir / file_name).exists() else "", detail=detail if not valid else detail)
            okay = okay and valid
        return okay

    def tui_shell(self) -> bool:
        """Scripted headless-shell contract: CLI --dt, hull cp, mfs env."""
        script = "\n".join([
            "export composite.hull=1",
            "touch ell 0 2 0 2 4 5",
            "cp sel",
            "stat 0",
            "stat 1",
            "env",
            "status",
            "exit",
            "",
        ])
        log_path = self.run_dir / "tui-shell-contract.log"
        command = [str(SRC_DIR / _exe("mpe-tui")), "--shell", "--dt", "0.01"]
        try:
            proc = subprocess.run(command, input=script, text=True, capture_output=True,
                                  cwd=SRC_DIR, env=self.env, timeout=60)
            output = proc.stdout + proc.stderr
            rc = proc.returncode
        except (OSError, subprocess.TimeoutExpired) as error:
            output, rc = f"shell invocation failed: {error}\n", None
        log_path.write_text(output, encoding="utf-8")
        failures: list[str] = []
        if rc != 0:
            failures.append(f"exit code {rc}")
        if "dt=0.01000" not in output:
            failures.append("--dt did not reach shell status")
        if not re.search(r"obj 0\s+id=\d+\s+ell\b", output):
            failures.append("source hull missing from stat 0")
        if not re.search(r"obj 1\s+id=\d+\s+ell\b", output):
            failures.append("cp changed hull into another body type")
        if "[mfs]" not in output or "[unknown]" in output:
            failures.append("env did not name the mfs registry category")
        self.add("tui-shell-contract", "tui", "FAIL" if failures else "PASS", kind="test",
                 return_code=rc, log=str(log_path.relative_to(PROJECT_ROOT)),
                 detail="; ".join(failures))
        return not failures

    def engine_build(self) -> bool:
        print("\n--- Full GTK engine build and deterministic flags ---")
        build, _ = self.command("engine-clean-rebuild", "engine", [MAKE_CMD, "-B", "engine"], cwd=SRC_DIR,
                                timeout=1200)
        flags, _ = self.command("engine-check-flags", "engine", [MAKE_CMD, "check-flags"], cwd=SRC_DIR,
                                timeout=60)
        version_ok = False
        # Current checkout is a dirty post-release development head; tagged
        # v16R1 releases use a3_version_string="v16R1" + a3_release_freeze=1.
        header = SRC_DIR / "core" / "mpe_version.h"
        if header.is_file():
            version_ok = 'a3_version_string "v16R1-dev"' in header.read_text(encoding="utf-8")
        self.add("engine-version-contract", "engine", "PASS" if version_ok else "FAIL", kind="contract",
                 return_code=0 if version_ok else 1, detail="expected v16R1-dev version macro" if not version_ok else "")
        return build.status == "PASS" and flags.status == "PASS" and version_ok

    def run_profile(self) -> bool:
        try:
            entries, legacy, paranoia = self.source_registries()
        except (OSError, ValueError) as error:
            self.add("test-registry-discovery", "harness", "FAIL", kind="contract", return_code=None, detail=str(error))
            return False

        okay = self.python_contracts()
        if self.test_filter and self.test_filter not in {name for name, _ in entries}:
            if self.test_filter in paranoia:
                return self.build_and_run_targets(paranoia, "paranoia")
            if self.test_filter in legacy:
                return self.build_and_run_targets(legacy, "legacy")
            self.add("test-filter", "harness", "FAIL", kind="contract", return_code=None,
                     detail=f"unknown exact test name: {self.test_filter}")
            return False
        stage_ok = self.core_suite(entries)
        okay = stage_ok and okay
        if self.profile in {"quick", "full"} and not self.test_filter:
            stage_ok = self.potatoworld()
            okay = stage_ok and okay
        if self.profile in {"physics", "full"} and not self.test_filter:
            stage_ok = self.build_and_run_targets(legacy, "legacy")
            okay = stage_ok and okay
            stage_ok = self.build_and_run_targets(paranoia, "paranoia")
            okay = stage_ok and okay
        if self.profile == "full" and not self.test_filter:
            stage_ok = self.core_suite(entries, sanitizer=True)
            okay = stage_ok and okay
            # Remove the sanitizer-instrumented embedded MFS objects/plugin so
            # later normal builds cannot reuse them (and vice versa).
            if not self.embedded_mfs_clean("suite-v2-sanitizer-mfs-clean-after"):
                okay = False
            stage_ok = self.build_and_run_targets(legacy, "legacy", sanitizer=True)
            okay = stage_ok and okay
            stage_ok = self.build_and_run_targets(paranoia, "paranoia", sanitizer=True)
            okay = stage_ok and okay
            stage_ok = self.engine_build()
            okay = stage_ok and okay
            stage_ok = self.mfs()
            okay = stage_ok and okay
            stage_ok = self.mfs(sanitizer=True)
            okay = stage_ok and okay
            stage_ok = self.tui()
            okay = stage_ok and okay
            stage_ok = self.tui_shell()
            okay = stage_ok and okay
            stage_ok = self.tui(sanitizer=True)
            okay = stage_ok and okay
        return okay


def keep_qa_runs() -> int:
    """How many per-run artifact directories to retain (default 10)."""
    try:
        return max(1, int(os.environ.get("MPE_KEEP_QA_RUNS", "10")))
    except ValueError:
        return 10


def prune_run_dirs(current: Path, keep: int) -> None:
    """Delete old qa_runs directories, never the current one or a symlink.

    The full profile writes tens of MB per run; 268 historical runs were 1.7 GB
    of ignored local data. This is retention, not history rewriting: only
    timestamped run directories are candidates, and deletion failures are
    ignored so a read-only/partially-owned tree cannot fail a test run.
    """
    runs = current.parent
    if not runs.is_dir():
        return
    candidate = re.compile(r"\d{8}T\d{6}Z-\d+")
    try:
        entries = list(runs.iterdir())
    except OSError:
        return
    directories = sorted(
        (path for path in entries
         if path.is_dir() and not path.is_symlink() and candidate.fullmatch(path.name)),
        key=lambda path: path.name,
    )
    doomed = directories[:-keep] if keep > 0 else directories
    for old in doomed:
        if old.resolve() == current.resolve():
            continue
        try:
            shutil.rmtree(old)
        except OSError:
            pass


def create_run_dir() -> tuple[str, Path]:
    if PROJECT_TEMP.is_symlink():
        raise RuntimeError("project temp directory must not be a symlink")
    PROJECT_TEMP.mkdir(parents=True, exist_ok=True)
    base = PROJECT_TEMP.resolve()
    run_id = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ") + f"-{os.getpid()}"
    run_dir = base / "qa_runs" / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    if not run_dir.resolve().is_relative_to(base):
        raise RuntimeError("refusing to write test artifacts outside the project temp directory")
    prune_run_dirs(run_dir, keep_qa_runs())
    return run_id, run_dir


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--profile", choices=("quick", "physics", "full"), default="full",
                        help="quick: canonical; physics: canonical + isolated legacy/paranoia; full: everything (default)")
    parser.add_argument("--test",
                        help="run one exact canonical, legacy, or paranoia test (DIAGNOSTIC ONLY: "
                             "skips the regime matrix and the summary contract, so a green "
                             "--test run does not imply suite-green)")
    parser.add_argument("--allow-skip", action="store_true",
                        help="accept self-skipped suite cases ([SKIP] lines); without it, "
                             "any skip fails the strict contract")
    parser.add_argument("--list", action="store_true", help="list dynamically discovered tests and profiles")
    parser.add_argument("--suite", nargs="?", const="all", help="compatibility alias for the canonical C suite")
    parser.add_argument("--include-paranoia", action="store_true", help="compatibility alias for --profile physics")
    parser.add_argument("--all", action="store_true", help="compatibility option; canonical suite includes diagnostics")
    return parser


def list_tests() -> int:
    try:
        entries = discover_suite_entries(SUITE_SOURCE.read_text(encoding="utf-8"))
        legacy, paranoia = discover_make_targets(MAKEFILE.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        print(f"Cannot discover tests: {error}", file=sys.stderr)
        return 2
    print("Profiles: quick, physics, full (default)")
    print("\nCanonical suite v2:")
    for name, diag in entries:
        print(f"  {name}{' [informational]' if diag else ''}")
    print("\nIsolated legacy suite:")
    for name in legacy:
        print(f"  {name}")
    print("\nParanoia suite:")
    for name in paranoia:
        print(f"  {name}")
    print("\nAdditional full-profile checks: ASan/UBSan, MFS, PotatoWorld (also in quick), TUI snapshots, GTK engine build")
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.list:
        return list_tests()
    if args.include_paranoia:
        args.profile = "physics"
    if args.suite is not None:
        if args.profile != "full" and args.profile != "quick":
            print("--suite cannot be combined with --profile physics/full", file=sys.stderr)
            return 2
        if args.suite != "all":
            args.test = args.suite
        args.profile = "quick"
    if args.all:
        args.profile = "quick"
    try:
        run_id, run_dir = create_run_dir()
    except (OSError, RuntimeError) as error:
        print(f"Cannot create project-local test run directory: {error}", file=sys.stderr)
        return 2
    metadata = {
        "schema": "mpe-test-run/v1",
        "run_id": run_id,
        "profile": args.profile,
        "project_root": str(PROJECT_ROOT),
        "source_tree": "v16R1/src",
        "started_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "python": sys.version.split()[0],
    }
    runner = Runner(args.profile, run_dir, args.test, allow_skip=args.allow_skip)
    print(f"MPE test runner | profile={args.profile} | run={run_id}")
    print(f"Artifacts: {run_dir}")
    # DESPOT-2026-10-04: C tests run with cwd=SRC_DIR and use CWD-relative
    # status/engine.cfg[.backup]. A test that saves config (or runs F11
    # torture paths) can clobber the developer's real file — the 2026-10-04
    # engine.cfg incident. Snapshot before, diff after, restore + fail.
    _cfg_paths = [SRC_DIR / "status" / "engine.cfg", SRC_DIR / "status" / "engine.cfg.backup"]
    _cfg_before: dict[str, bytes | None] = {}
    for _p in _cfg_paths:
        try:
            _cfg_before[str(_p)] = _p.read_bytes() if _p.is_file() else None
        except OSError:
            _cfg_before[str(_p)] = None
    okay = runner.run_profile()
    _cfg_mutated: list[str] = []
    for _p in _cfg_paths:
        try:
            _after = _p.read_bytes() if _p.is_file() else None
        except OSError:
            _after = None
        if _after != _cfg_before[str(_p)]:
            _cfg_mutated.append(_p.name)
            try:
                if _cfg_before[str(_p)] is None:
                    if _p.is_file():
                        _p.unlink()
                else:
                    _p.write_bytes(_cfg_before[str(_p)])
            except OSError:
                pass
    if _cfg_mutated:
        runner.add("config-mutation-contract", "harness", "FAIL", kind="contract", return_code=None,
                   detail=f"profile mutated and was restored: {sorted(_cfg_mutated)}; "
                          "C tests must not write status/engine.cfg* as a side effect")
        okay = False
    write_reports(run_dir, metadata, runner.results)
    counts = result_counts(runner.results)
    print("\n=== MPE verification summary ===")
    print(f"Checks: {counts['total']} | passed: {counts['passed']} | failed: {counts['failed']} | "
          f"skipped: {counts['skipped']} | xfailed: {counts['xfailed']} | "
          f"informational: {counts['informational']} | blocking failures: {counts['blocking_failures']}")
    print(f"JSON: {run_dir / 'summary.json'}")
    print(f"JUnit: {run_dir / 'junit.xml'}")
    return 0 if okay and counts["blocking_failures"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
