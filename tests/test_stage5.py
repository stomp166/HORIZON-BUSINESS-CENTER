"""Stage 05 fire protection: consistency of the generated reports (pure Python, no Blender)."""

import json
from collections import Counter

import pytest

REPORTS = "HBC_Stage5_Reports"


@pytest.fixture(scope="module")
def q(repo_root):
    return json.loads((repo_root / REPORTS / "HBC_FireProtection_Quantities.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def elements(repo_root):
    data = json.loads((repo_root / REPORTS / "HBC_FireProtection_Elements.json").read_text(encoding="utf-8"))
    return data["elements"]


def test_stage5_script_present(repo_root):
    assert (repo_root / "horizon_bc_stage5_fire_protection.py").is_file()


def test_element_ids_unique_and_counted(q, elements):
    ids = [e["id"] for e in elements]
    assert len(ids) == len(set(ids)) == q["objects_total"]
    assert sum(q["count_by_category"].values()) == q["objects_total"]
    assert Counter(e["system"] for e in elements) == Counter(q["count_by_system"])


def test_heads_on_all_levels_and_shared_mesh(q, elements):
    assert sorted(q["sprinkler_heads_by_level"]) == ["L01", "L02", "L03", "L04", "L05", "L06"]
    sh = q["sprinkler_heads"]
    assert sh["placed"] == sum(q["sprinkler_heads_by_level"].values())
    assert sh["placed"] + sh["omitted"] == sh["grid_positions_planned"]
    assert sum(1 for e in elements if e["category"] == "Sprinkler") == sh["placed"]
    assert q["linked_instances"]["unique_meshes"] < q["objects_total"]


def test_required_parts_present(q):
    assert q["pipe_length_m_by_system_dn"].get("SPR DN150", 0) > 0
    assert any(k.startswith("Fire Pump") for k in q["equipment"])
    assert q["fittings"].get("Elbow", 0) > 0 and q["fittings"].get("Tee", 0) > 0
    assert sum(q["supports"].values()) > 0
    assert q["review_camera"]["name"] == "CAM_FP_Review"


def test_clash_summary_consistent(q):
    cc = q["clash_check"]
    assert cc["hard_clashes_existing"] == len(cc["existing"])
    assert cc["hard_clashes_internal"] == len(cc["internal"])
    assert cc["penetrations_in_proposed_openings"] == len(cc["penetrations"])


def test_open_items_and_disclaimer(q, repo_root):
    assert "NOT for construction" in q["disclaimer"]
    assert q["open_items_carried"]["stage_03_3"] == {
        "hydraulic_trapeze_support_pairs_intersecting": 24,
        "structural_openings_awaiting_approval": 28,
        "anchor_details_awaiting_confirmation": 96,
    }
    report = (repo_root / REPORTS / "HBC_Stage5_Report_UA.txt").read_text(encoding="utf-8")
    assert "Не для будівництва" in report
