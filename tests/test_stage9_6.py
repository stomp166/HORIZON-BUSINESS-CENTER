"""Stage 09.6 final presentation: checks on the Stage 09.6 report against Stage 08 (no Blender)."""

import json

import pytest

FPS = 60


@pytest.fixture(scope="module")
def rep(repo_root):
    p = repo_root / "HBC_Stage9_6_Reports" / "HBC_Stage9_6_Final.json"
    assert p.is_file(), p
    return json.loads(p.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def s8(repo_root):
    p = repo_root / "HBC_Stage8_Reports" / "HBC_Stage8_Statistics.json"
    return json.loads(p.read_text(encoding="utf-8"))


def test_source_output_timeline(rep):
    assert rep["source_blend"] == "HORIZON_BC_STAGE_09_5.blend"
    assert rep["output_blend"] == "HORIZON_BC_STAGE_09_6.blend"
    t = rep["timeline"]
    assert t["fps"] == FPS and t["stage_frames"] == [1681, t["final_frames"]]
    assert 30.0 <= t["final_duration_s"] <= 40.0 and t["reason"]
    assert rep["checks"]["keys_1_to_1680_unchanged"] is True


def test_join_1680_1681_continuous(rep):
    b = rep["checks"]["camera_motion"]["boundary_f1680_f1681"]
    assert b["max_step_change_speed_m_s"] < 0.12
    assert b["rate_steps_across_join_deg_s"] <= b["rate_steps_before_join_deg_s"] + 0.1
    assert b["accel_steps_across_join_m_s2"] <= b["accel_steps_before_join_m_s2"] + 0.1


def test_settle_motion(rep):
    m = rep["checks"]["camera_motion"]
    lo, hi = m["speed_m_s_range_after_1680"]
    assert 0.1 < lo < hi <= 2.6 and m["speed_monotonic_non_increasing"] is True   # decelerates, never stops
    assert m["max_accel_m_s2"] < 3.0 and m["max_jerk_m_s3"] < 30.0
    assert m["max_rotation_rate_deg_s"] < 5.0 and m["max_roll_deg"] == 0.0 and m["lens_mm"] == 35.0
    assert 0.1 < m["end_speed_m_s"] < 1.0                                          # subtle drift at the end


def test_framing_and_panel_clear(rep):
    f = rep["checks"]["framing"]
    assert f["cropped"] is False and f["building_points_inside_panel"] == 0
    assert f["min_gap_while_card_visible_px"] >= 16.0
    ff = f["final_frame"]
    assert ff["width_fraction"] >= 0.6 and ff["centre_u"] < 0.5


def test_panel_values_match_stage8(rep, s8):
    rows = {r["key"]: r for r in rep["statistics_panel"]["rows"]}
    assert list(rows) == ["floors", "disciplines", "elements", "network", "clashes"]
    b = {x["label"]: x for x in s8["building"]}
    assert rows["floors"]["display"] == b["Floors (above ground, occupied)"]["display_value"] == "6"
    ec = s8["animation"]["element_counters"]
    total = [x for x in ec if x["label"] == "MEP engineering"][0]["value"]
    assert rows["disciplines"]["value"] == len(ec) - 1 == 5
    assert rows["elements"]["value"] == total == sum(x["value"] for x in ec if x["label"] != "MEP engineering")
    assert rows["elements"]["display"] == "30,605"
    net = [x for x in s8["animation"]["network_counters"] if x["label"] == "Combined MEP network"][0]["value"]
    assert rows["network"]["display"] == f"{net / 1000:.2f} km" == "20.17 km"
    assert round((net - 1.11) / 1000, 2) == round((net + 1.11) / 1000, 2)      # stable against the 1.1 m discrepancy
    cc = [x for x in s8["clash_counters"] if x["label"] == "Physical clashes resolved"][0]
    assert rows["clashes"]["display"] == cc["display_value"] == "388"
    txt = json.dumps(rep["statistics_panel"]).lower()
    assert "agent" not in txt and "0 open" not in txt and "clash-free" not in txt
    assert any("not for construction" in x for x in rep["statistics_panel"]["footnote"])


def test_panel_timing(rep):
    t = rep["statistics_panel"]["timing"]
    assert 26.75 <= t["panel_start_s"] <= 27.5
    starts = t["rows_start_s"]
    assert all(b > a for a, b in zip(starts, starts[1:], strict=False))         # staggered rows
    assert t["final_numbers_hold_s"] >= 3.0


def test_polish_after_approved_frames(rep):
    p = rep["polish"]
    v, g = p["slab_veil_alpha"], p["eevee_gi_distance_m"]
    assert v["frames"][0] >= 1680 and 0.08 <= v["to"] < v["from"] == 0.22
    assert g["frames"][0] >= 1681 and g["to"] > 0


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
    n = rep["timeline"]["final_frames"]
    assert p["f1680_psnr_vs_0905"] >= 45.0
    assert p["mp4_frames_duration"][0] == n
    assert p["mp4_frames_duration"][1] == pytest.approx(n / FPS, abs=0.02)
    assert p["segment_frames_duration"][0] == n - 1561 + 1
    assert p["contact_sheet"]["interval_s"] == 0.25 and p["contact_sheet"]["tiles"] >= 30
    assert p["frame_difference"]["n_spikes"] == 0
    c = p["join_clip"]
    assert c["complete"] is True and c["quarter_frames"] >= 4 * (c["frames"][1] - c["frames"][0] + 1) - 4
    assert len(p["reference_comparison"]) >= 6


@pytest.fixture(scope="module")
def snd(repo_root):
    p = repo_root / "HBC_Stage9_6_Reports" / "HBC_Stage9_6_Soundtrack.json"
    if not p.is_file():
        pytest.skip("soundtrack report not generated yet")
    return json.loads(p.read_text(encoding="utf-8"))


def test_soundtrack_master(snd, rep):
    assert snd["sample_rate"] == 48000 and snd["channels"] == 2 and snd["bits"] == 24
    assert snd["duration_s"] == pytest.approx(rep["timeline"]["final_duration_s"], abs=0.01)
    assert 105 <= snd["bpm"] <= 120
    m = snd["master_loudness"]
    assert m["integrated_lufs"] == pytest.approx(-14.0, abs=0.5) and m["true_peak_dbtp"] <= -1.0
    assert snd["mastering"]["normalization_type"] == "linear"
    assert "no samples" in snd["license"]
    ev = snd["events_s"]
    assert ev["impact_3d"] % (60.0 / snd["bpm"]) == pytest.approx(0.0, abs=1e-6)       # sync points on the beat
    assert ev["climax_stats"] == rep["statistics_panel"]["timing"]["panel_start_s"]


def test_soundtrack_mux(snd, rep):
    mx = snd.get("mux")
    if mx is None:
        pytest.skip("video not muxed yet")
    st = {s["codec_type"]: s for s in mx["probe"]["streams"]}
    v, a = st["video"], st["audio"]
    assert int(v["nb_frames"]) == rep["timeline"]["final_frames"] and v["r_frame_rate"] == "60/1"
    assert a["codec_name"] == "aac" and a["sample_rate"] == "48000" and a["channels"] == 2
    assert 280000 <= int(a["bit_rate"]) <= 330000
    assert float(mx["probe"]["format"]["duration"]) == pytest.approx(rep["timeline"]["final_duration_s"], abs=0.05)
    assert mx["loudness_after_aac"]["true_peak_dbtp"] <= -1.0


@pytest.fixture(scope="module")
def music2(repo_root):
    p = repo_root / "HBC_Stage9_6_Reports" / "HBC_Music_REV2.json"
    if not p.is_file():
        pytest.skip("music REV2 report not generated yet")
    return json.loads(p.read_text(encoding="utf-8"))


def test_music_rev2_variants(music2, rep):
    v = music2["variants"]
    assert sorted(v) == ["A", "B", "C"]
    assert len({d["key"] for d in v.values()}) == 3 and len({d["groove"] for d in v.values()}) == 3
    assert "no samples" in music2["license"]
    assert music2["duration_s"] == pytest.approx(rep["timeline"]["final_duration_s"], abs=0.01)
    for d in v.values():
        assert d["mastering"]["normalization_type"].startswith("linear")
        for k in ("loudness_wav", "loudness_mp4_aac"):
            assert d[k]["integrated_lufs"] == pytest.approx(-14.0, abs=0.5) and d[k]["true_peak_dbtp"] <= -1.5
        st = {s["codec_type"]: s for s in d["probe"]["streams"]}
        assert int(st["video"]["nb_frames"]) == rep["timeline"]["final_frames"] and st["video"]["r_frame_rate"] == "60/1"
        a = st["audio"]
        assert a["codec_name"] == "aac" and a["sample_rate"] == "48000" and a["channels"] == 2
        assert 280000 <= int(a["bit_rate"]) <= 330000
        m = {int(k): x for k, x in d["momentary_lufs_per_s"].items()}
        assert max(m[s] for s in range(1, 9)) < min(m[s] for s in range(14, 26)) - 1.0   # intro quieter than body
        assert m[33] < m[27] - 5.0                                                       # resolved ending
