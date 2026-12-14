"""Stage 09.4 interior MEP flythrough: checks on the Stage 09.4 report (no Blender)."""

import json
import math

import pytest

FPS = 60


@pytest.fixture(scope="module")
def rep(repo_root):
    p = repo_root / "HBC_Stage9_4_Reports" / "HBC_Stage9_4_Flythrough.json"
    assert p.is_file(), p
    return json.loads(p.read_text(encoding="utf-8"))


def test_source_output_timeline(rep):
    assert rep["source_blend"] == "HORIZON_BC_STAGE_09_3_REV2.blend"
    assert rep["output_blend"] == "HORIZON_BC_STAGE_09_4.blend"
    t = rep["timeline"]
    assert t["fps"] == FPS and t["project_frames"] == 2400 and t["stage_frames"] == [1021, 1320]
    assert rep["checks"]["keys_1_to_1020_unchanged"] is True
    segs = rep["segments"]
    assert segs[0]["frames"][0] == 1021 and segs[-1]["frames"][1] == 1320
    assert all(a["frames"][1] == b["frames"][0] for a, b in zip(segs, segs[1:], strict=False))


def test_start_state_inherited_from_0903(rep):
    s = rep["checks"]["start_state_f1020"]
    assert s["location"] == pytest.approx([6.2, 27.3, 10.3], abs=1e-3)
    assert s["height_above_floor_m"] == pytest.approx(1.9, abs=0.05)
    assert s["velocity_m_s"][0] == pytest.approx(6.5, abs=0.1) and abs(s["velocity_m_s"][1]) < 0.05
    assert s["lens_mm"] == 35.0 and s["clip_start_m"] <= 0.1
    assert all(abs(x) < 0.5 for x in s["rotation_rate_deg_s"])


def test_boundary_1020_1021_continuous(rep):
    b = rep["checks"]["camera_motion"]["boundary_f1020_f1021"]
    assert b["max_step_change_speed_m_s"] < 0.12          # < 7.2 m/s2 equivalent between neighbouring frames
    assert b["max_step_change_rate_deg_s"] < 0.5
    sp = b["speed_m_s"]
    assert abs(sp[3] - sp[2]) < 0.05 and abs(sp[4] - sp[3]) < 0.05


def test_flight_motion_limits(rep):
    m = rep["checks"]["camera_motion"]
    lo, hi = m["speed_m_s_range"]
    assert lo >= 3.5 and hi <= 8.0 and m["frames_slower_than_3_m_s"] == 0
    assert m["max_accel_m_s2"] < 8.0 and m["max_jerk_m_s3"] < 60.0
    assert m["max_yaw_rate_deg_s"] < 120.0 and m["max_yaw_accel_deg_s2"] < 400.0
    assert m["max_tilt_rate_deg_s"] < 20.0 and m["max_roll_deg"] == 0.0 and m["lens_mm"] == 35.0
    yaw = [v["yaw_deg"] for v in m["samples"].values()]
    assert yaw[0] == pytest.approx(0.0, abs=0.5) and 80.0 < max(yaw) < 110.0   # left turn into the wing bay
    assert -20.0 < yaw[-1] < 40.0                                            # then right, facing the east wing


def test_camera_clear_of_geometry(rep):
    c = rep["checks"]["camera_clearance"]
    assert c["ok"] is True and c["frames"] == [1021, 1320]
    assert c["min_distance_m"] > c["radius_m"] >= 0.5 and c["n_step_ray_hits"] == 0 and c["frames_below_radius"] == 0
    assert c["near_clip_m"] <= 0.1


def test_end_state_at_courtyard_opening(rep):
    e = rep["end_state_frame_1320"]
    x, y, z = e["location"]
    assert 16.5 < x < 20.0 and 43.0 < y < 49.5 and 10.3 < z < 11.0       # wing face between columns F-3 and G-3
    vx, vy, vz = e["velocity_m_s"]
    assert math.hypot(vx, vy) > 4.0 and vx > 2.0 and vz > 0.0               # forward into the courtyard, rising
    assert e["tilt_rate_deg_s"] > 0.0


def test_progressive_reveal_of_other_floors(rep):
    r = rep["checks"]["reveal"]
    assert set(r["objects_by_level"]) == {"L01", "L02", "L04", "L05", "L06", "RF"}
    assert r["objects_total"] == sum(r["objects_by_level"].values()) > 20000
    assert r["R_before_f1021"] < 0 and r["front_frames"][0] >= 1021 and r["all_complete_by_frame"] <= 1300
    assert any("HVAC_RiserFloorBrackets" in x for x in r["multi_storey_kept_hidden"])
    fr = r["fraction_complete_and_started_every_30_frames"]
    for a, b in zip(fr, fr[1:], strict=False):
        assert b[1] >= a[1] and b[2] >= a[2] and b[1] <= b[2] + 1e-9
    assert fr[-1][1] == 1.0
    mat = rep["checks"]["materials"]
    assert mat["materials_patched"] > 0 and not mat["materials_skipped"] and len(mat["l03_clip_copies_linked"]) >= 2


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
    assert p["f1020_psnr_vs_0903_rev2"] >= 45.0
    assert p["mp4_frames_duration"][0] == 1320 and p["interior_frames_duration"][0] == 300
    assert len(p["stills"]) == 6 and p["contact_sheet"]["tiles"] == 21
    for c in p["clips"].values():
        n = c["frames"][1] - c["frames"][0] + 1
        assert c["complete"] is True and c["quarter_frames"] >= 4 * n - 4
        assert c["quarter_duration_s"] == pytest.approx(c["expected_duration_s"], abs=0.1)
    assert p["frame_difference"]["n_spikes"] == 0 and p["route_image"]
