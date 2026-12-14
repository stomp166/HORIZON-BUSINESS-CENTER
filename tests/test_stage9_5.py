"""Stage 09.5 courtyard exit and full-building reveal: checks on the Stage 09.5 report (no Blender)."""

import json

import pytest

FPS = 60


@pytest.fixture(scope="module")
def rep(repo_root):
    p = repo_root / "HBC_Stage9_5_Reports" / "HBC_Stage9_5_Reveal.json"
    assert p.is_file(), p
    return json.loads(p.read_text(encoding="utf-8"))


def test_source_output_timeline(rep):
    assert rep["source_blend"] == "HORIZON_BC_STAGE_09_4.blend"
    assert rep["output_blend"] == "HORIZON_BC_STAGE_09_5.blend"
    t = rep["timeline"]
    assert t["fps"] == FPS and t["project_frames"] == 2400 and t["stage_frames"] == [1231, 1680]
    assert rep["checks"]["keys_1_to_1230_unchanged"] is True
    segs = rep["segments"]
    assert segs[0]["frames"][0] == 1231 and segs[-1]["frames"][1] == 1680
    assert all(b["frames"][0] in (a["frames"][1], a["frames"][1] + 1) for a, b in zip(segs, segs[1:], strict=False))


def test_join_1230_1231_continuous(rep):
    b = rep["checks"]["camera_motion"]["boundary_f1230_f1231"]
    assert b["max_step_change_speed_m_s"] < 0.12
    # the join adds no step larger than the approved 09.4 motion already has just before it
    assert b["rate_steps_across_join_deg_s"] <= b["rate_steps_before_join_deg_s"] + 0.1
    assert b["accel_steps_across_join_m_s2"] <= b["accel_steps_before_join_m_s2"] + 0.1


def test_motion_limits(rep):
    m = rep["checks"]["camera_motion"]
    lo, hi = m["speed_m_s_range"]
    assert lo >= 2.0 and hi <= 45.0
    assert m["max_accel_m_s2"] < 30.0 and m["max_jerk_m_s3"] < 150.0    # ~95 m pull-back in about 4 s
    assert m["max_yaw_rate_deg_s"] < 120.0 and m["max_tilt_rate_deg_s"] < 45.0
    assert m["max_roll_deg"] == 0.0 and m["lens_mm"] == 35.0
    assert 1.0 < m["end_speed_m_s"] < 4.0                                  # slow residual drift for Stage 09.6


def test_choreography(rep):
    s = rep["checks"]["camera_motion"]["samples"]
    assert s["1261"]["yaw_deg"] < 40.0          # refined exit: facing the east wing earlier (09.4: ~48 deg at 1260)
    assert s["1350"]["pitch_deg"] > 10.0         # rising in the courtyard looking up at the opposite wing
    z = [v["camera"][2] for k, v in s.items() if int(k) >= 1280]
    assert all(b >= a for a, b in zip(z, z[1:], strict=False))     # rises continuously
    assert s["1679"]["pitch_deg"] < -10.0        # elevated three-quarter view at the end


def test_camera_clear_of_geometry(rep):
    c = rep["checks"]["camera_clearance"]
    assert c["ok"] is True and c["frames"] == [1231, 1680]
    assert c["min_distance_m"] > c["radius_m"] >= 0.5 and c["n_step_ray_hits"] == 0 and c["frames_below_radius"] == 0
    assert c["near_clip_m"] <= 0.1


def test_final_composition(rep):
    f = rep["checks"]["final_framing"]
    assert f["cropped"] is False
    assert f["u_range"][0] >= 0.02 and f["u_range"][1] <= 0.80 and f["v_range"][0] >= 0.05 and f["v_range"][1] <= 0.97
    assert f["width_fraction"] >= 0.6 and f["centre_u"] < 0.5           # large, slightly left of centre
    r = f["reserved_lower_right"]
    assert r["u_from"] <= 0.75 and r["v_below"] >= 0.30 and r["building_points_inside"] == 0


def test_presentation_reveal(rep):
    p = rep["presentation"]
    sf = p["slab_fade"]
    assert 0.1 <= sf["alpha_min"] <= 0.4 and sf["crossfade_s"] >= 0.3
    lv = {r["level"] for r in sf["slabs"]}
    assert lv == {"L02", "L03", "L04", "L05", "L06"}
    for r in sf["slabs"]:                       # no pop: duplicate starts invisible, original goes under an opaque one
        assert r["visible_from"] < r["duplicate_from_frame"] < r["original_hidden_from_frame"]
        assert r["alpha_duplicate_at_first_frame"] < 0.01 and r["alpha_duplicate_when_original_hidden"] == 1.0
    start = {r["level"]: r["fade_s"][0] for r in sf["slabs"]}
    assert start["L06"] < start["L05"] < start["L04"] < start["L03"] < start["L02"]     # top floor first
    g = p["ground"]
    assert g["visible_from_frame"] >= 1231 and g["elevation_m"] == pytest.approx(-0.21, abs=0.005)
    s = p["signage"]["north_face_copies"]
    assert len(s) == 2 and all(r["data_shared_with"] in ("SIGN_Horizon", "SIGN_BusinessCenter") for r in s)
    assert len(p["restored_risers"]) == 2
    h = rep["checks"]["hidden_mep"]
    assert h["not_rendered_at_end"] == len(h["kept_hidden_on_purpose"]) == 1


def test_open_items_and_disclaimer(rep):
    o = rep["open_items_carried"]
    assert o["stage_03_3"] == {"trapeze_support_pairs_intersecting": 24, "proposed_openings": 28,
                               "anchor_details": 96}
    assert (o["stage_04_openings"], o["stage_05_openings"], o["stage_06_openings"]) == (18, 2, 19)
    assert "not for construction" in o["note"]


def test_preview_outputs(rep):
    p = rep.get("preview")
    if p is None:
        pytest.skip("preview not rendered yet")
    assert p["f1230_psnr_vs_0904"] >= 45.0
    assert p["mp4_frames_duration"][0] == 1680 and p["reveal_frames_duration"][0] == 480
    assert len(p["stills"]) == 8 and p["contact_sheet"]["tiles"] == 33
    for c in p["clips"].values():
        n = c["frames"][1] - c["frames"][0] + 1
        assert c["complete"] is True and c["quarter_frames"] >= 4 * n - 4
        assert c["quarter_duration_s"] == pytest.approx(c["expected_duration_s"], abs=0.1)
    e = p["empty_frame_share"]
    assert sum(e["stage_09_5"]) < sum(e["stage_09_4"])
    assert p["frame_difference"]["n_spikes"] == 0 and p["route_image"]
