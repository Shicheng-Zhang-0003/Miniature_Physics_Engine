"""Cross-check user-facing docs against the code they describe.

These are deliberately narrow: each test pins one drift that was found in the
2026-10-23 review. They run inside the runner-contract phase, so a future
change that updates the code but not the prose fails the quick profile instead
of shipping a plausible lie.
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
V16R1 = ROOT / "v16R1"


def read(rel: str) -> str:
    return (ROOT / rel).read_text(encoding="utf-8")


class DocsConsistencyTests(unittest.TestCase):
    def test_shooter_default_matches_the_code_and_user_guide(self) -> None:
        intake = read("v16R1/src/ecosystem/mfs/modules/ftc/submodules/intake.c")
        match = re.search(r"s_launch_elev_deg\s*=\s*([0-9.]+)f", intake)
        self.assertIsNotNone(match, "intake.c launch-elevation default not found")
        default = match.group(1).rstrip("0").rstrip(".")
        guide = read("v16R1/how_to_use.md")
        self.assertIn(f"| Shooter launch elevation (deg) | {default} |", guide)
        # The stock aim text used to say 50° after the code moved to 65°.
        self.assertNotRegex(guide, r"\b50°")
        self.assertNotIn("defaults 1.0, 50", guide)

    def test_windows_support_story_is_consistent(self) -> None:
        guide = read("v16R1/how_to_use.md")
        limits = read("v16R1/KNOWN_LIMITATIONS.md")
        self.assertIn("Windows is unsupported as a release target", guide)
        self.assertIn("Windows build exists", limits)
        self.assertNotIn("Windows is not supported.", guide)

    def test_tui_stage_swap_commands_are_not_stubs(self) -> None:
        tui = read("v16R1/src/tui/tui_shell.c")
        self.assertNotIn("(registry-based, stubbed)", tui)
        self.assertIn("mpe_find_broadphase", tui)
        self.assertIn("mpe_find_solver", tui)

    def test_joint_pool_status_is_not_contradictory(self) -> None:
        work = read("v16R1/REMAINING_WORK.md")
        self.assertIn("- [x] Joint pools cleared inside `physics_world_init`", work)
        self.assertNotIn("- [ ] Uninitialized joint pools", work)

    def test_reference_materials_comment_matches_the_ignore_rule(self) -> None:
        ignore = read(".gitignore")
        self.assertNotIn("references stay", ignore)
        self.assertRegex(ignore, r"(?m)^reference_materials/\s*$")

    def test_empty_world_memory_claim_matches_the_allocator(self) -> None:
        header = read("v16R1/src/core/physics_world.h")
        architecture = read("v16R1/ARCHITECTURE.md")
        self.assertNotIn("costs kilobytes instead of megabytes", header)
        self.assertNotIn("An empty world costs kilobytes", architecture)
        self.assertIn("low single-digit MB", header)

    def test_step_path_docs_describe_one_canonical_step(self) -> None:
        limits = read("v16R1/KNOWN_LIMITATIONS.md")
        work = read("v16R1/REMAINING_WORK.md")
        self.assertNotIn("Unification is a maintenance item", limits)
        self.assertIn("both now call the same `physics_world_step()`", limits)
        self.assertIn("Superseded 2026-10-23", work)
        self.assertIn("- [x] Replace the duplicate GUI and headless physics pipelines", work)
        self.assertNotIn("Unification stays a\n  maintenance item", work)

    def test_canonical_suite_counts_match_registry(self) -> None:
        registry = read("v16R1/src/tests/mpe_suite_main.c")
        entries = re.findall(
            r'^\s*\{"([a-z0-9_]+)",\s*[^,]+,\s*([01])\},\s*$', registry, re.M
        )
        total = len(entries)
        blocking = sum(1 for _, flag in entries if flag == "0")
        self.assertEqual((total, blocking), (120, 118), "registry changed without doc update")
        self.assertIn(f"currently {total} entries, {blocking} blocking", read("docs/GLOSSARY.md"))
        testing = read("v16R1/TESTING.md")
        self.assertIn(f"canonical C suite ({total} cases)", testing)
        self.assertIn(f"Canonical C Suite ({total} cases, {blocking} blocking", testing)
        self.assertIn(
            f"expects {total}/{blocking} green",
            read("v16R1/install/linux/linux_install_instructions.md"),
        )
        self.assertIn(
            f"canonical C suite: {total} registered / {blocking} blocking",
            read("v16R1/src/makefile"),
        )

    def test_stale_version_and_series_count_comments_are_gone(self) -> None:
        self.assertNotIn("v15S", read("v16R1/PHYSICS.md"))
        self.assertNotIn("18 terms total", read("v16R1/src/core/det_math.h"))
        self.assertIn("9 nonzero terms", read("v16R1/src/core/det_math.h"))


if __name__ == "__main__":
    unittest.main()
