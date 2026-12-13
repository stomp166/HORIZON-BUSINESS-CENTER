"""Stage 07 visual coordination: consistency of the generated report data (pure Python, no Blender)."""

import json

import pytest

REPORTS = "HBC_Stage7_Reports"
REQUIRED_GROUPS = {"ARCH_FACADE", "ARCH_EXT_WALLS", "ARCH_ROOF", "ARCH_SLABS", "ARCH_COLUMNS", "MEP_HVAC",
                   "MEP_HYDRONIC", "MEP_PLUMBING", "MEP_FIRE", "MEP_ELECTRICAL", "HELPERS"}
REQUIRED_LEVELS = {"L01", "L02", "L03", "L04", "L05", "L06", "RF"}


@pytest.fixture(scope="module")
def j(repo_root):
    return json.loads((repo_root / REPORTS / "HBC_Stage7_Coordination.json").read_text(encoding="utf-8"))


def test_stage7_files_present(repo_root):
    assert (repo_root / "horizon_bc_stage7_visual_coordination.py").is_file()
    assert (repo_root / REPORTS / "HBC_Stage7_Report_UA.txt").is_file()


def test_nothing_deleted(j):
    m = j["model"]
    assert m["deleted"] == 0 and m["system_geometry_changed"] is False
    assert m["objects_after"] == m["objects_before"] + m["added"]["cameras"] + m["added"]["route_curves"]
    assert m["materials_after"] == m["materials_before"]


def test_visibility_controls(j):
    vc = j["visibility_controls"]
    assert set(vc["groups"]) >= REQUIRED_GROUPS and set(vc["levels"]) >= REQUIRED_LEVELS
    assert {"ALL", "ARCH_OVERVIEW", "MEP_EXPOSED", "CUTAWAY_L03"} <= set(vc["presets"])
    assert sum(vc["objects_by_group"].values()) == vc["objects_classified"]
    assert all("HELPERS" in p["off"] for p in vc["presets"].values())
    assert set(vc["objects_by_group"]) >= REQUIRED_GROUPS


def test_review_cameras(j):
    cams = {c["name"]: c for c in j["cameras"]}
    assert {"CAM_S7_02_L03_FLYTHROUGH", "CAM_S7_03_MEP_OVERVIEW", "CAM_S7_04_ARCH_OVERVIEW"} <= set(cams)
    for c in cams.values():
        if "framing" in c:
            assert c["framing"]["cropped"] is False, c["name"]
    assert cams["CAM_S7_05_FINAL_STATS"]["framing"]["points_in_free_box"] == 0
    assert cams["CAM_S7_02_L03_FLYTHROUGH"]["camera_bubble_hit"] is None


def test_routes_clear(j):
    assert len(j["camera_routes"]) >= 3
    for r in j["camera_routes"]:
        assert r["clear"] and r["blocked_samples"] == 0, r["name"]


def test_before_after_documented(j):
    ba = j["before_after"]
    assert 2 <= len(ba) <= 3
    for b in ba:
        assert b["source"]["file"] == "HBC_HeatingCooling_Corrections.json"
        assert b["actions"] and b["before_geometry"] and b["after_geometry"]
        refs = b["before_geometry"] + b["after_geometry"]
        assert all(r["exists"] for r in refs), b["id"]


def test_open_items_carried(j):
    o = j["open_items_carried"]
    assert o["stage_03_3"] == {"hydraulic_trapeze_support_pairs_intersecting": 24,
                               "structural_openings_awaiting_approval": 28, "anchor_details_awaiting_confirmation": 96}
    assert o["stage_04"]["proposed_openings_awaiting_approval"] == 18
    assert o["stage_05"]["proposed_L01_slab_openings_awaiting_approval"] == 2
    assert o["stage_06"]["proposed_core_wall_openings_awaiting_approval"] == 19
