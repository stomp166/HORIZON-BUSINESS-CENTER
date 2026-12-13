"""Stage 09.1 technical drawing: checks on HBC_Stage9_1_Drawing.json (plain Python, no Blender)."""

import json

import pytest

LAYERS = ["SHEET", "LEGEND", "GRID", "DIMENSIONS", "ARCH", "HVAC", "HEATING", "COOLING", "FCU", "COLD_WATER",
          "HOT_WATER", "RECIRCULATION", "DRAINAGE", "RAINWATER", "SANITARY", "FIRE", "ELECTRICAL", "LIGHTING",
          "ANNO_MAIN", "ANNO_DETAIL"]
SYSTEM_COLOURS = ["SA", "RA", "HWF", "HWR", "CHWF", "CHWR", "DCW", "DHW", "DHWR", "SAN", "RW", "SPR", "ELP"]


@pytest.fixture(scope="module")
def dwg(repo_root):
    path = repo_root / "HBC_Stage9_1_Reports" / "HBC_Stage9_1_Drawing.json"
    assert path.is_file(), path
    return json.loads(path.read_text(encoding="utf-8"))


def test_source_and_disclaimer(dwg):
    assert dwg["input"]["file"] == "HORIZON_BC_STAGE_07.blend"
    assert dwg["output"] == "HORIZON_BC_STAGE_09_1.blend"
    assert "NOT for construction" in dwg["disclaimer"]


def test_layers_present_and_mep_drawn(dwg):
    assert list(dwg["layers"]) == LAYERS
    for name, layer in dwg["layers"].items():
        assert layer["faces"] > 0, name
        if name in LAYERS[5:18]:
            assert layer["source_elements"] > 0, name


def test_plan_matches_source_camera(dwg):
    src = dwg["source_camera"]
    assert src["name"] == "CAM_S7_01_PLAN_TOP_L03"
    assert src["rotation_deg"] == [0.0, -0.0, -90.0]
    assert dwg["checks"]["elements_off_their_3d_footprint"] == 0


def test_sheet_clean(dwg):
    k = dwg["checks"]
    assert k["faces_outside_frame"] == 0
    assert k["faces_in_counters_zone"] == 0
    assert k["main_annotation_overlaps"] == 0
    assert k["detail_label_overlaps"] == 0
    assert k["reveal_test_heating_faces"]["ok"] is True
    w, h = dwg["sheet"]["width_m"], dwg["sheet"]["height_m"]
    assert abs(w / h - 16 / 9) < 1e-3


def test_dimensions_from_grid(dwg):
    dims = dwg["dimensions_mm"]
    assert dims.count(8400) == 15
    assert 68000 in dims and 59600 in dims
    assert dwg["grid"]["every_column_on_grid"] is True


def test_system_colours_and_modes(dwg):
    for key in SYSTEM_COLOURS:
        assert dwg["colours"][key]["hex"].startswith("#"), key
    assert set(dwg["modes"]) == {"DRAWING_2D", "DETAIL", "ARCH_ONLY", "MODEL_3D"}
    assert dwg["modes"]["ARCH_ONLY"] == ["SHEET", "GRID", "DIMENSIONS", "ARCH"]


def test_model_preserved_and_previews(dwg):
    m = dwg["model_preserved"]
    assert m["existing_cameras_kept"] is True
    assert m["objects_after"] - m["objects_before"] == len(LAYERS) + 3  # layers + 2 cameras + counters zone
    assert len(dwg["previews"]) == 3


def test_open_items_carried(dwg):
    o = dwg["open_items_carried"]
    assert o["stage_03_3"] == {"hydraulic_trapeze_support_pairs_intersecting": 24,
                               "structural_openings_awaiting_approval": 28,
                               "anchor_details_awaiting_confirmation": 96}
    assert (o["stage_04"], o["stage_05"], o["stage_06"]) == (18, 2, 19)
