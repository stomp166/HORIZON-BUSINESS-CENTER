"""Stage 06 electrical: consistency of the generated reports (pure Python, no Blender)."""

import json
from collections import Counter

import pytest

REPORTS = "HBC_Stage6_Reports"
LEVELS = ["L01", "L02", "L03", "L04", "L05", "L06"]


@pytest.fixture(scope="module")
def q(repo_root):
    return json.loads((repo_root / REPORTS / "HBC_Electrical_Quantities.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def elements(repo_root):
    data = json.loads((repo_root / REPORTS / "HBC_Electrical_Elements.json").read_text(encoding="utf-8"))
    return data["elements"]


def test_stage6_script_present(repo_root):
    assert (repo_root / "horizon_bc_stage6_electrical.py").is_file()


def test_element_ids_unique_and_counted(q, elements):
    ids = [e["id"] for e in elements]
    assert len(ids) == len(set(ids)) == q["objects_total"]
    assert sum(q["count_by_category"].values()) == q["objects_total"]
    assert Counter(e["system"] for e in elements) == Counter(q["count_by_system"])
    assert q["linked_instances"]["unique_meshes"] < q["objects_total"]


def test_trays_boards_and_risers_on_all_levels(elements, q):
    for cat in ("Cable Tray", "Electrical Equipment", "Cable Tray Support", "Lighting Fixture"):
        assert {e["level"] for e in elements if e["category"] == cat} >= set(LEVELS), cat
    assert q["length_m_by_type"]["Cable Tray Run (Perforated 300x100)"] > 0
    assert q["length_m_by_type"]["Rising Busbar Trunking 1600 A"] > 0
    assert q["equipment"]["Floor Distribution Board (Lighting + Small Power)"] == len(LEVELS)


def test_luminaires_consistent(q, elements):
    lu = q["luminaires"]
    assert sorted(q["luminaires_by_level"]) == LEVELS
    assert lu["placed"] == sum(q["luminaires_by_level"].values())
    assert lu["placed"] + lu["omitted"] == lu["grid_positions_planned"]
    assert sum(1 for e in elements if e["category"] == "Lighting Fixture") == lu["placed"]


def test_clash_summary_and_openings(q):
    cc = q["clash_check"]
    assert cc["hard_clashes_existing"] == len(cc["existing"])
    assert cc["hard_clashes_internal"] == len(cc["internal"])
    assert cc["penetrations_in_proposed_openings"] == len(cc["penetrations"])
    assert {p["bwo"] for p in cc["penetrations"]} <= {b["id"] for b in q["builders_work_proposed"]}


def test_camera_open_items_and_disclaimer(q, repo_root):
    assert q["review_camera"]["name"] == "CAM_ELEC_Review"
    assert q["review_camera"]["active_camera_changed"] is False
    assert "NOT for construction" in q["disclaimer"]
    assert q["open_items_carried"]["stage_03_3"] == {
        "hydraulic_trapeze_support_pairs_intersecting": 24,
        "structural_openings_awaiting_approval": 28,
        "anchor_details_awaiting_confirmation": 96,
    }
    report = (repo_root / REPORTS / "HBC_Stage6_Report_UA.txt").read_text(encoding="utf-8")
    assert "Не для будівництва" in report
