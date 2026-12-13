"""Stage 09.2 REV2 drawing animation: checks on HBC_Stage9_2_Animation.json (plain Python, no Blender)."""

import json

import pytest

MEP_LAYERS = ["HVAC", "HEATING", "COOLING", "FCU", "COLD_WATER", "HOT_WATER", "RECIRCULATION", "DRAINAGE",
              "RAINWATER", "SANITARY", "FIRE", "ELECTRICAL", "LIGHTING"]
DISCIPLINES = ["HVAC", "HEATING & COOLING", "PLUMBING", "FIRE PROTECTION", "ELECTRICAL"]


def load(path):
    assert path.is_file(), path
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def anim(repo_root):
    return load(repo_root / "HBC_Stage9_2_Reports" / "HBC_Stage9_2_Animation.json")


@pytest.fixture(scope="module")
def dwg(repo_root):
    return load(repo_root / "HBC_Stage9_1_Reports" / "HBC_Stage9_1_Drawing.json")


@pytest.fixture(scope="module")
def s8(repo_root):
    return load(repo_root / "HBC_Stage8_Reports" / "HBC_Stage8_Statistics.json")


def test_source_and_disclaimer(anim):
    assert anim["revision"] == 2
    assert anim["input"]["file"] == "HORIZON_BC_STAGE_09_1.blend" and anim["input"]["opened_read_only"]
    assert anim["output"] == "HORIZON_BC_STAGE_09_2_REV2.blend"
    assert "NOT for construction" in anim["disclaimer"]
    assert "AI-agent wording" in anim["reference"]["not_reproduced"]


def test_timeline_60fps(anim):
    t = anim["timeline"]
    assert (t["fps"], t["frames"], t["seconds"]) == (60, [1, 600], 10.0)
    assert t["project_frames"] == [1, 2400] and t["project_seconds"] == 40.0
    assert t["resolution_target"] == [1920, 1080] and t["scene_camera"] == "CAM_S92_DRAWING"
    assert t["markers"]["S93_START"] == 601 and "frame_60 = 2 * frame_30 - 1" in t["retiming"]["rule"]


def test_disciplines_cover_all_layers(anim):
    d = anim["disciplines"]
    assert list(d) == DISCIPLINES
    layers = [n for v in d.values() for n in v["layers"]]
    assert sorted(layers) == sorted(MEP_LAYERS)
    assert all(v["colours"]["white_contrast"] >= 4.0 for v in d.values())


def test_continuous_parallel_growth(anim):
    g, k = anim["growth"], anim["checks"]
    assert set(g["layers"]) == set(MEP_LAYERS)
    assert k["growing_spine_faces_share"] > 0.3            # lines grow along their length
    assert sum(v["faces_growing"] for v in g["layers"].values()) > 5000
    assert k["elements_started_from_network_or_source"]["network"] > 0.95 * anim["counters"]["elements_drawn"]["final"]
    act = k["disciplines_drawing_in_view_per_frame_1_to_7_5s"]
    assert act["mean"] >= 3.0 and act["frames_with_at_least_2"] >= 0.95 * act["frames"]
    assert k["frames_without_drawing_in_view_1_to_8s"] <= 15
    assert k["mep_finish_frame"] <= 520 and k["annotations_finish_frame"] <= 558  # complete before the hold
    assert all(v["faces_without_element"] == 0 for v in g["layers"].values())


def test_counters_match_drawing(anim, dwg):
    c, k = anim["counters"], anim["checks"]
    drawn = sum(dwg["layers"][n]["source_elements"] for n in MEP_LAYERS)
    assert c["elements_drawn"]["final"] == drawn and c["elements_drawn"]["display"] == f"{drawn:,}"
    assert c["elements_drawn"]["l03_engineering_elements_stage8"] >= drawn
    assert (c["disciplines"], c["systems"]) == (5, 11)
    pf = c["per_frame"]
    assert len(pf["frame"]) == 600 and pf["elements"][-1] == drawn
    assert 0 < pf["elements"][0] < 0.15 * drawn                 # opening already active, counter still low
    assert all(b >= a for a, b in zip(pf["elements"], pf["elements"][1:], strict=False))
    assert max(b - a for a, b in zip(pf["elements"], pf["elements"][1:], strict=False)) < 50  # no bursts
    assert k["counter_recount_ok"] and all(v["ok"] for v in k["counter_recount_on_evaluated_meshes"])
    assert k["counters_monotonic"] and k["all_elements_drawn_by_frame"] <= 520


def test_length_kept_for_later(anim, s8):
    n = anim["counters"]["detailed_statistics"]["network_length"]
    total = next(m for m in s8["network_lengths"] if m["key"] == "network_total")
    assert n["stage8_method_reproduced"]
    assert abs(n["whole_model_same_rule_m"] - total["model_value"]) < 0.05
    assert abs(n["final_m"] - n["all_l03_m"]) < 0.01 and n["final_m"] < total["raw_value"] / 3


def test_camera(anim, dwg):
    k, cam = anim["checks"]["camera"], anim["camera_samples"]
    full = next(c for c in dwg["cameras"] if c["name"] == "CAM_S91_DWG_FULL")
    assert cam[-1]["frame"] == 600 and cam[-1]["ortho"] == pytest.approx(full["ortho_scale"], abs=0.01)
    assert cam[0]["ortho"] < 35                                  # close-up start
    assert k["view_inside_sheet_all_frames"] and k["frames_without_motion_before_hold"] <= 2
    assert k["max_pan_speed_frame_widths_per_s"] <= 0.5 and k["max_zoom_rate_log_per_s"] <= 1.0


def test_panel_and_labels(anim):
    k, p, lab = anim["checks"], anim["panel"], anim["labels"]
    x0, y0, x1, y1 = p["rect_px"]
    assert x0 >= 24 and y0 >= 24 and x1 <= 470 and y1 <= 110     # compact, upper left, clear of bubble J
    assert k["panel_text_fits"] and k["drawing_faces_under_panel_at_full_view"] == 0
    assert p["lines"][0].startswith("5 MEP DISCIPLINES") and "ELEMENTS DRAWN" in p["lines"][0]
    assert "AGENT" not in " ".join(p["lines"] + lab["names"]).upper()
    assert lab["names"] == DISCIPLINES and lab["cap_px"] >= 10
    assert k["label_overlap_frames"] == 0
    assert all(v["visible_frames"] > 0 for v in k["labels"].values())


def test_sheet_additions(anim):
    s = anim["sheet_additions"]
    assert s["key_plan_loops"] >= 1 and s["faces"] > 0
    assert [r[0] for r in s["revisions"]] == ["REV", "P1", "P2"] and s["title_block_revision"] == "P2 - CONCEPT"
    assert any("NOT FOR CONSTRUCTION" in n for n in s["notes"])
    assert any("PARTITIONS, DOORS" in n for n in s["notes"])
    assert anim["missing_architectural_information"]


def test_model_preserved(anim):
    k, m = anim["checks"], anim["model_preserved"]
    assert k["geometry_unchanged"] and k["model_objects_unchanged"]
    assert m["objects_after"] - m["objects_before"] == len(m["new_objects"])


def test_preview_recorded(anim):
    p = anim.get("preview")
    if not p:
        pytest.skip("preview not rendered")
    assert p["frames"] == 600 and p["fps"] == 60 and p["resolution"] == [1920, 1080]
    assert p["mp4"] == "HBC_S92_REV2_preview_1920x1080_60fps.mp4"
    assert sorted(v["frame"] for v in p["stills_1920x1080"].values()) == [60, 180, 300, 420, 540, 600]
    assert p["contact_sheet"]["interval_s"] == 0.5


def test_open_items_carried(anim):
    o = anim["open_items_carried"]
    assert o["stage_03_3"] == {"hydraulic_trapeze_support_pairs_intersecting": 24,
                               "structural_openings_awaiting_approval": 28,
                               "anchor_details_awaiting_confirmation": 96}
    assert (o["stage_04"], o["stage_05"], o["stage_06"]) == (18, 2, 19)
