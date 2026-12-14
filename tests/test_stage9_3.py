"""Stage 09.3 REV2 coordination review, 2D-to-3D transition and descent: checks on the REV2 report (no Blender)."""

import json

import pytest

FPS = 60


def load(path):
    assert path.is_file(), path
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def rep(repo_root):
    return load(repo_root / "HBC_Stage9_3_Reports" / "HBC_Stage9_3_REV2_Coordination.json")


@pytest.fixture(scope="module")
def base(repo_root):
    return load(repo_root / "HBC_Stage9_3_Reports" / "HBC_S93_sprinkler_baseline.json")


def test_source_output_disclaimer(rep):
    assert rep["input"]["file"] == "HORIZON_BC_STAGE_09_1.blend" and rep["input"]["opened_read_only"]
    assert rep["output"] == "HORIZON_BC_STAGE_09_3_REV2.blend"
    assert "NOT for construction" in rep["disclaimer"] and "not certified" in rep["disclaimer"]
    assert "edd3b95" in rep["baseline"] and "not touched" in rep["baseline"]
    assert rep["revision"]["rev"] == 2


def test_timeline_native_60fps(rep):
    t = rep["timeline"]
    assert t["fps"] == FPS and t["frames"] == [1, 1020] and t["project_frames"] == [1, 2400]
    s = t["segments"]
    assert s["drawing_09_2"] == [1, 540] and s["coordination_review"] == [541, 690]
    assert s["transition_2d_3d"] == [691, 840] and s["approach"] == [841, 930]
    assert s["descent_and_entry"] == [931, 1020] and s["next_stage_09_4_starts"] == 1021
    m = t["markers"]
    assert (m["S93_COORDINATION"], m["S93_TRANSITION"], m["S93_3D_HANDOVER"]) == (541, 691, 700)
    assert (m["S93_APPROACH"], m["S93_DESCENT"], m["S93_END"], m["S94_START"]) == (841, 931, 1020, 1021)


def test_sprinkler_heads_wait_for_their_pipe(rep, base):
    after, before = rep["checks"]["sprinklers_after_fix"], base["sprinklers"]
    assert after["heads"] == before["heads"] == after["heads_on_drawn_pipe"] > 0
    assert after["premature_heads"] == 0 and after["max_frames_before_pipe"] <= 3
    assert before["premature_heads"] > 0 or before["max_frames_before_pipe"] > after["max_frames_before_pipe"]
    assert after["rule"] == before["rule"]


def test_drawing_complete_by_9s(rep):
    k = rep["checks"]
    assert k["opening_counter_recount_ok"] is True
    assert k["opening_all_elements_drawn_by_frame"] <= 540
    assert k["opening_label_overlap_frames"] <= k["opening_label_overlap_frames_09_2_method"]
    assert k["labels_faded_at_end_of_drawing"]["frames"][1] <= 556, "labels gone while the review panel fades in"
    cr = rep["part_a"]["contrast_ramp"]
    assert 427 <= cr["frames"][0] < cr["frames"][1] <= 540
    for m in cr["materials"].values():
        b, a = (sum(int(h[i:i + 2], 16) for i in (1, 3, 5)) for h in (m["before"], m["after"]))
        assert a < b


def test_coordination_counts_from_records(rep):
    c = rep["part_b"]["counts"]
    assert c["issues_identified"] == c["resolved"] + c["pending_review"]
    assert c["pending_review"] == c["pending_structural_approval"] + c["open"] > 0
    assert (c["issues_identified"], c["resolved"], c["pending_review"]) == (84, 64, 20)
    k = rep["checks"]["coordination_counts"]
    assert k["findings"] == c["issues_identified"] and k["RESOLVED"] == c["resolved"]
    markers = rep["part_b"]["markers"]
    assert sum(mk["findings"] for mk in markers) == c["issues_identified"] == k["findings"]
    assert all(mk["appear"] >= 541 and mk["turn"] <= 690 for mk in markers)


def test_counters_monotonic_and_final(rep):
    p = rep["part_b"]["panel"]
    assert p["monotonic"] is True and rep["checks"]["counters_final_match_records"] is True
    pf = p["per_frame"]
    for a, b in zip(pf["identified"], pf["identified"][1:], strict=False):
        assert b >= a
    for i, r, q in zip(pf["identified"], pf["resolved"], pf["pending"], strict=True):
        assert i == r + q
    assert pf["pending"][-1] > 0, "never claim zero outstanding issues"


def test_markers_only_on_l03_and_roof_case_excluded(rep):
    k = rep["checks"]
    assert k["markers_level"] == "L03" and k["markers_inside_building_footprint"] is True
    for mk in rep["part_b"]["markers"]:
        assert 8.4 <= mk["finding_z_mean"] <= 12.3, mk
    ex = {e["id"]: e["reason"] for e in rep["part_b"]["excluded"]}
    assert any("S33-A029" in i and "RF" in r for i, r in ex.items())
    assert all("S33-A029" not in i for mk in rep["part_b"]["markers"] for i in mk["issues"])


def test_short_callouts_are_resolved_cases(rep):
    cs = {c["issue"]: c for c in rep["part_b"]["callouts"]}
    assert set(cs) == {"S3-ISS-038", "S3-ISS-039"}
    for c in cs.values():
        assert "RESOLVED REV1" in c["lines"][0] and len(c["lines"]) == 2
        assert c["frames_visible"][1] <= 700
    resolved = {i for mk in rep["part_b"]["markers"] if mk["status"] == "RESOLVED" for i in mk["issues"]}
    assert set(cs) <= resolved


def test_handover_pixel_matched(rep):
    h = rep["checks"]["handover"]
    assert h["frame"] == 700 and h["max_px_difference_ortho_vs_perspective"] < 0.5
    d = h["mean_px_displacement_per_frame_f697_to_f703"]
    assert max(d) - min(d) < 0.25
    assert rep["checks"]["perspective_view_corners_off_paper_while_paper_visible"] == 0
    assert rep["checks"]["ortho_view_inside_sheet_within_1px_frames_1_to_handover"] is True


def test_camera_motion_continuous(rep):
    m = rep["checks"]["camera_motion"]
    # magnitudes include the deliberate dive (15.5-17 s); continuity is checked frame by frame at the boundaries
    assert m["max_centre_speed_frame_widths_s"] < 1.2 and m["max_centre_accel_frame_widths_s2"] < 5.0
    assert m["max_zoom_rate_log_s"] < 1.5 and m["max_zoom_accel_log_s2"] < 3.5
    assert m["max_tilt_rate_deg_s"] < 60.0
    assert m["frames_at_rest"] <= 3, "no hold on the drawing"
    for f in (541, 691, 700, 841, 931):        # C2 across each boundary: no jump in the per-frame change
        for series in m[f"around_f{f}"].values():
            steps = [b - a for a, b in zip(series, series[1:], strict=False)]
            jumps = [abs(b - a) for a, b in zip(steps, steps[1:], strict=False)]
            assert max(jumps) < 0.01, (f, series)


def test_descent_clear_of_geometry(rep):
    c = rep["checks"]["camera_clearance"]
    assert c["ok"] is True and c["n_step_ray_hits"] == 0 and c["frames_below_radius"] == 0
    assert c["min_distance_m"] > c["radius_m"] >= 0.5 and c["near_clip_m"] <= 0.1
    assert c["frames"] == [841, 1020]


def test_ends_inside_moving_forward(rep):
    e = rep["camera"]["end_state_frame_1020"]
    x, y, z = e["location"]
    assert 0.0 < x < 17.0 and 25.5 < y < 33.3 and 8.6 < z < 11.1, "inside the west wing under the services"
    assert e["velocity_m_s"][0] > 3.0 and e["lens_mm"] == 35.0, "keeps moving into Stage 09.4"


def test_3d_reveal_preserves_model_and_hides_strays(rep):
    k = rep["checks"]
    assert k["model_matrix_basis_unchanged"] is True and k["model_world_matrix_at_frame_1_equals_basis"] is True
    assert k["collapsed_geometry_top_below_paper"]["ok"] is True
    assert all(v == 1.0 for v in k["rise_scale_at_frame_1020"].values())
    assert k["l03_objects_skipped_superseded_or_markers"] == 0
    assert [m["object"] for m in k["l03_multi_storey_objects_kept_hidden"]] == [
        "HVAC_RiserFloorBrackets_SUP-WE-L02-L06-03465"]
    sc = k["section_clip"]
    assert sc["z_section_top"] == 12.4 and all(o.startswith("PLB_Pipe_RW") for o in sc["section_top_objects"])
    assert sc["hanger_rod_objects"] > 0 and sc["z_hanger_rods"] < 12.05
    assert "unchanged" in rep["model_preserved"]["engineering_geometry"]


def test_open_items_carried(rep):
    o = rep["open_items_carried"]
    assert o["stage_03_3"] == {"hydraulic_trapeze_support_pairs_intersecting": 24,
                               "structural_openings_awaiting_approval": 28, "anchor_details_awaiting_confirmation": 96}
    assert (o["stage_04"], o["stage_05"], o["stage_06"]) == (18, 2, 19)
