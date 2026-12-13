"""Stage 09.2 drawing animation: checks on HBC_Stage9_2_Animation.json (plain Python, no Blender)."""

import json

import pytest

MEP_LAYERS = ["HVAC", "HEATING", "COOLING", "FCU", "COLD_WATER", "HOT_WATER", "RECIRCULATION", "DRAINAGE",
              "RAINWATER", "SANITARY", "FIRE", "ELECTRICAL", "LIGHTING"]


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
    assert anim["input"]["file"] == "HORIZON_BC_STAGE_09_1.blend"
    assert anim["output"] == "HORIZON_BC_STAGE_09_2.blend"
    assert "NOT for construction" in anim["disclaimer"]


def test_timeline(anim):
    t = anim["timeline"]
    assert (t["fps"], t["frames"], t["seconds"]) == (30, [1, 240], 8.0)
    assert t["project_frames"] == [1, 1200]
    assert t["resolution_target"] == [1920, 1080]
    assert t["scene_camera"] == "CAM_S92_DRAWING"


def test_sequence_follows_brief(anim):
    seq = anim["sequence"]
    assert set(MEP_LAYERS) <= set(seq)
    start = {k: v["frames"][0] for k, v in seq.items()}
    order = ["HVAC", "HEATING", "COLD_WATER", "FIRE", "ELECTRICAL", "ANNO_MAIN"]
    assert [start[k] for k in order] == sorted(start[k] for k in order)
    assert start["HVAC"] <= 6  # first networks appear immediately
    for a, b in zip(order, order[1:], strict=False):
        assert seq[a]["frames"][1] > seq[b]["frames"][0], (a, b)  # natural overlap
    assert all(1 <= v["frames"][0] < v["frames"][1] <= 240 for v in seq.values())


def test_counters_match_drawing(anim, dwg):
    c, k = anim["counters"], anim["checks"]
    drawn = sum(dwg["layers"][n]["source_elements"] for n in MEP_LAYERS)
    assert c["elements_drawn"]["final"] == drawn
    pf = c["per_frame"]
    assert len(pf["frame"]) == 240 and pf["elements"][0] == 0 and pf["systems"][0] == 0
    assert pf["elements"][-1] == drawn
    assert all(b >= a for a, b in zip(pf["elements"], pf["elements"][1:], strict=False))
    assert all(b >= a for a, b in zip(pf["length_km"], pf["length_km"][1:], strict=False))
    assert c["mep_systems"]["final"] == f"{len(c['mep_systems']['layers'])} / {len(c['mep_systems']['layers'])}"
    assert k["counter_recount_ok"] and all(v["ok"] for v in k["counter_recount_on_evaluated_meshes"])
    assert k["counters_monotonic"]


def test_length_is_l03_and_stage8_rule(anim, s8):
    n = anim["counters"]["network_length"]
    total = next(m for m in s8["network_lengths"] if m["key"] == "network_total")
    assert n["stage8_method_reproduced"]
    assert abs(n["whole_model_same_rule_m"] - total["model_value"]) < 0.05
    assert abs(n["final_m"] - n["all_l03_m"]) < 0.01 and n["final_m"] < total["raw_value"] / 3
    assert n["display"] == f"{n['final_m'] / 1000:.2f} km"


def test_reveal_even_and_continuous(anim):
    k = anim["checks"]
    assert all(0.3 <= v <= 0.7 for v in k["elements_revealed_at_window_midpoint"].values())
    assert k["faces_revealed_at_progress_0_5"]["HEATING"]["stage9_2"] > 0.3  # 09.1 order: 0.081
    assert k["longest_idle_run_frames"] <= 3
    assert k["all_elements_drawn_by_frame"] <= anim["sequence"]["ANNO_MAIN"]["frames"][0] + 30


def test_camera_and_hud(anim, dwg):
    cam, k = anim["camera_keys"], anim["checks"]
    full = next(c for c in dwg["cameras"] if c["name"] == "CAM_S91_DWG_FULL")
    assert cam[-1]["frame"] == 240 and cam[-1]["ortho_scale"] == pytest.approx(full["ortho_scale"], abs=0.01)
    assert cam[-1]["center_xy"] == pytest.approx(full["center_xy"], abs=0.01)
    assert cam[0]["ortho_scale"] < 40  # close-up start
    assert k["camera"]["view_inside_sheet_all_frames"]
    assert k["camera"]["max_pan_speed_frame_widths_per_s"] <= 0.4
    assert k["hud_text_fits_panel"] and k["drawing_faces_under_panel_at_full_view"] == 0
    x0, y0, x1, _y1 = anim["hud"]["panel_frame_fraction"]
    assert x0 >= 0.02 and y0 >= 0.04 and x1 <= 0.195  # upper left, clear of the plan zone at the full view


def test_model_preserved(anim):
    k, m = anim["checks"], anim["model_preserved"]
    assert k["geometry_unchanged"] and k["model_objects_unchanged"]
    assert m["objects_after"] - m["objects_before"] == len(m["new_objects"])


def test_preview_recorded(anim):
    p = anim.get("preview")
    if not p:
        pytest.skip("preview not rendered")
    assert p["frames"] == 240 and p["fps"] == 30 and p["mp4"].endswith(".mp4")
    assert len(p["stills_1920x1080"]) == 3


def test_open_items_carried(anim):
    o = anim["open_items_carried"]
    assert o["stage_03_3"] == {"hydraulic_trapeze_support_pairs_intersecting": 24,
                               "structural_openings_awaiting_approval": 28,
                               "anchor_details_awaiting_confirmation": 96}
    assert (o["stage_04"], o["stage_05"], o["stage_06"]) == (18, 2, 19)
