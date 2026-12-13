"""Stage 08 statistics: consistency of HBC_Stage8_Statistics.json (plain Python, no Blender)."""

import json

import pytest

PUBLISHABLE = {"VERIFIED", "VERIFIED_AT_DISPLAY_PRECISION", "DOCUMENTED", "MEASURED_FROM_MODEL"}


@pytest.fixture(scope="module")
def stats(repo_root):
    path = repo_root / "HBC_Stage8_Reports" / "HBC_Stage8_Statistics.json"
    assert path.is_file(), path
    return json.loads(path.read_text(encoding="utf-8"))


def _all(stats):
    return {m["key"]: m for sec in ("building", "network_lengths", "counts", "equipment_by_category",
                                    "elements_by_system", "clash_counters") for m in stats[sec]}


def test_model_read_only(stats, repo_root):
    assert stats["source_model"]["file"] == "HORIZON_BC_STAGE_07.blend"
    assert stats["source_model"]["saved"] is False
    assert "save_as_mainfile" not in (repo_root / "horizon_bc_stage8_statistics.py").read_text(encoding="utf-8")
    assert "NOT for construction" in stats["disclaimer"]


def test_only_checked_values_are_published(stats):
    for m in _all(stats).values():
        if m["publish"]:
            assert m["status"] in PUBLISHABLE, m["key"]
            assert not m.get("uncertain"), m["key"]
        if m["status"] in ("DISCREPANCY", "SOURCE_ONLY"):
            assert not m["publish"], m["key"]


def test_no_double_counting(stats):
    a = _all(stats)
    pipes = a["pipe_hydronic"]["raw_value"] + a["pipe_plumbing"]["raw_value"] + a["pipe_fire"]["raw_value"]
    assert a["pipe_total"]["raw_value"] == pytest.approx(pipes, abs=0.02)
    net = pipes + sum(a[k]["raw_value"] for k in ("duct_hvac", "cable_tray", "cable_ladder", "busbar"))
    assert a["network_total"]["raw_value"] == pytest.approx(net, abs=0.05)
    systems = [m for m in stats["elements_by_system"] if m["key"] != "elements_total"]
    assert len(systems) == 5
    assert a["elements_total"]["raw_value"] == sum(m["raw_value"] for m in systems)


def test_clash_counters_balance_and_never_zero(stats):
    c = stats["physical_clashes"]
    assert c["unique_physical_pairs"] == sum(r["pairs"] for r in c["pairs_by_status_and_final_model_check"])
    assert c["resolved_verified"] + c["awaiting_structural_approval"] + c["open_unresolved"] == \
        c["unique_physical_pairs"]
    assert c["resolved_but_overlap_in_final_model"] == []
    assert c["open_unresolved"] == stats["carried_open_items"]["stage_03_3"][
        "hydraulic_trapeze_support_pairs_intersecting"] == 24
    assert c["open_unresolved_overlap_confirmed"] == c["open_unresolved"]
    assert c["physical_findings"] + c["engineering_remark_findings"] == c["documented_findings_total"]
    keys = {k["key"] for k in stats["animation"]["clash_counters"]}
    assert "clashes_open" not in keys and "clashes_resolved" in keys
    assert "Open:" in stats["animation"]["open_items_line"]


def test_clash_pairs_are_not_openings(stats):
    a = _all(stats)
    pairs = a["clash_pairs_pending_approval"]
    assert pairs["unit"] == "pairs" and pairs["raw_value"] == stats["physical_clashes"]["awaiting_structural_approval"]
    op = a["proposed_openings_awaiting_approval"]
    o = stats["carried_open_items"]
    assert op["raw_value"] == o["stage_03_3"]["structural_openings_awaiting_approval"] + o["stage_04"] + \
        o["stage_05"] + o["stage_06"]
    assert not op["publish"] and op["key"] not in {k["key"] for k in stats["animation"]["clash_counters"]}
    assert "171" not in json.dumps(stats["animation"]) and "openings awaiting" not in stats["animation"][
        "open_items_line"]


def test_elements_are_unique_active_records(stats):
    tot = _all(stats)["elements_total"]
    assert tot["unique_ids_in_model"] == tot["raw_value"] and tot["duplicate_ids_in_model"] == 0
    chk = tot["record_files_check"]
    assert all(v["matches_model"] for v in chk.values())
    hvac = _all(stats)["elements_hvac"]["raw_value"]
    assert sum(v["active_records"] for v in chk.values()) + hvac == tot["raw_value"]
    d = next(x for x in stats["discrepancies"] if x["metric"] == "hydronic summary categories")
    assert d["status"] == "EXPLAINED" and sum(d["double_counted_in_summary"].values()) == d["record"] - d["model"]


def test_issues_deduplicated(stats):
    i = stats["issues"]
    assert i["unique_issues_after_dedup"] <= i["issue_records"]["total"]
    assert sum(i["unique_issues_by_status"].values()) == i["unique_issues_after_dedup"]
    assert i["unique_issues_by_status"].get("UNRESOLVED", 0) >= 1


def test_final_overlay_ready_for_stage9(stats):
    ov = stats["animation"]["final_overlay"]
    assert 5 <= len(ov) <= 7
    a = _all(stats)
    for o in ov:
        assert a[o["key"]]["publish"], o["key"]
        assert o["label"] == o["label"].upper() and o["label"].isascii()
        assert {"value", "unit", "raw_value", "status"} <= set(o)
    assert all(e["value"] > 0 for e in stats["animation"]["element_counters"])


def test_carried_open_items(stats):
    o = stats["carried_open_items"]
    assert o["stage_03_3"] == {"hydraulic_trapeze_support_pairs_intersecting": 24,
                               "structural_openings_awaiting_approval": 28,
                               "anchor_details_awaiting_confirmation": 96}
    assert (o["stage_04"], o["stage_05"], o["stage_06"]) == (18, 2, 19)
