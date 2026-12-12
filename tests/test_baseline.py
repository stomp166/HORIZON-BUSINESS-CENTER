"""Lightweight baseline checks for the next stages. No Blender, no rebuild of earlier stages."""

import ast
import gzip

EXPECTED_SCRIPTS = {
    "horizon_bc_stage1.py",
    "horizon_bc_stage2_hvac.py",
    "horizon_bc_stage3_heating_cooling.py",
    "horizon_bc_stage3_1_heating_cooling_corrections.py",
    "horizon_bc_stage3_2_support_gap_corrections.py",
    "horizon_bc_stage3_3_support_coordination.py",
}

# Stage 03.3 open items that later stages must carry forward unchanged.
OPEN_ITEMS = ("не усунуто 24", "28 запропонованих отворів", "96 анкерних кріплень")


def test_stage_scripts_present(stage_scripts):
    assert {p.name for p in stage_scripts} >= EXPECTED_SCRIPTS


def test_stage_scripts_parse(stage_scripts):
    for path in stage_scripts:
        ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


def test_stage_03_3_open_items_recorded(repo_root):
    text = (repo_root / "HBC_Stage3_3_Reports" / "HBC_Stage3_3_Summary_UA.txt").read_text(encoding="utf-8")
    for item in OPEN_ITEMS:
        assert item in text, item


def test_large_binaries_ignored(repo_root):
    patterns = (repo_root / ".gitignore").read_text(encoding="utf-8").split()
    for pattern in ("*.blend", "*.zip", "renders/"):
        assert pattern in patterns


def test_stage_03_3_blend_readable(stage_03_3_blend):
    """Header check only (BLENDER magic, plain or gzip); geometry is not re-validated."""
    assert stage_03_3_blend.is_file(), stage_03_3_blend
    with stage_03_3_blend.open("rb") as fh:
        head = fh.read(12)
    if head[:2] == b"\x1f\x8b":
        with gzip.open(stage_03_3_blend, "rb") as fh:
            head = fh.read(12)
    elif head[:4] == b"\x28\xb5\x2f\xfd":  # zstd (Blender 3.0+); magic check only
        return
    assert head.startswith(b"BLENDER"), head
