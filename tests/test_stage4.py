"""Stage 04 plumbing: consistency of the generated reports (pure Python, no Blender)."""

import json
from collections import Counter

import pytest

REPORTS = "HBC_Stage4_Reports"


@pytest.fixture(scope="module")
def q(repo_root):
    return json.loads((repo_root / REPORTS / "HBC_Plumbing_Quantities.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def elements(repo_root):
    data = json.loads((repo_root / REPORTS / "HBC_Plumbing_Elements.json").read_text(encoding="utf-8"))
    return data["elements"]


def test_stage4_script_present(repo_root):
    assert (repo_root / "horizon_bc_stage4_plumbing.py").is_file()


def test_element_ids_unique_and_counted(q, elements):
    ids = [e["id"] for e in elements]
    assert len(ids) == len(set(ids)) == q["objects_total"]
    assert sum(q["count_by_category"].values()) == q["objects_total"]
    assert Counter(e["system"] for e in elements) == Counter(q["count_by_system"])


def test_all_six_levels_have_fixtures(q):
    fx = q["fixtures_by_level"]
    assert sorted(fx) == ["L01", "L02", "L03", "L04", "L05", "L06"]
    per_level = {lvl: sum(v.values()) for lvl, v in fx.items()}
    assert len(set(per_level.values())) == 1


def test_required_systems_and_parts_present(q):
    for s in ("MCW", "DCW", "DHW", "DHWR", "SAN", "RW"):
        assert q["pipe_length_m_by_system"].get(s, 0) > 0, s
    assert q["fittings"].get("Elbow", 0) > 0 and q["fittings"].get("Tee", 0) > 0
    assert q["valves_and_accessories"].get("Isolation Valve (Ball)", 0) > 0
    assert sum(q["supports"].values()) > 0


def test_clash_summary_consistent(q):
    cc = q["clash_check"]
    assert cc["hard_clashes_existing"] == len(cc["existing"])
    assert cc["hard_clashes_internal"] == len(cc["internal"])
    assert cc["penetrations_in_proposed_openings"] == len(cc["penetrations"])
    bwo_ids = {b["id"] for b in q["builders_work_proposed"]}
    assert {p["bwo"] for p in cc["penetrations"]} <= bwo_ids


def test_open_items_and_disclaimer(q, repo_root):
    assert "NOT for construction" in q["disclaimer"]
    assert q["stage_03_3_open_items_carried"] == {
        "hydraulic_trapeze_support_pairs_intersecting": 24,
        "structural_openings_awaiting_approval": 28,
        "anchor_details_awaiting_confirmation": 96,
    }
    report = (repo_root / REPORTS / "HBC_Stage4_Report_UA.txt").read_text(encoding="utf-8")
    for n in ("24", "28", "96"):
        assert n in report
