"""HORIZON BUSINESS CENTER - Stage 09.2 REV2: cinematic animated BIM/MEP drawing of level L03.

Opens HORIZON_BC_STAGE_09_1.blend read-only and saves HORIZON_BC_STAGE_09_2_REV2.blend with the first 10 s of the
40 s animation on a native 60 fps master timeline (frames 1-600 of 2400):

* continuous line drawing - every pipe, duct and cable-tray run of the Stage 09.1 L03 drawing grows along its
  length at its true width (geometry nodes: per-corner start frame, speed, route coordinate and direction, evaluated
  from the scene frame, no keyframes); fittings, terminals and equipment scale in when their route reaches them;
  annotation tags type in once the networks around them are drawn;
* the five disciplines grow in parallel from their risers and distribution points along the connected networks
  (time-domain multi-source Dijkstra over stored parent chains and touching elements, junction-accurate: a branch
  starts when the main has reached it); source start times follow the camera, the drawing speed of each layer is
  set so that the plan is complete during the pull-back;
* new orthographic camera CAM_S92_DRAWING sampled at every native frame from a C2 spline (zoom interpolated in log
  space without overshoot), ending on the full Stage 09.1 sheet with a short hold;
* coloured discipline labels that follow the real drawing fronts in view (smoothed, collision-free, fading), and a
  compact horizontal info panel with the live count of unique L03 elements drawn;
* sheet additions in the free left column of the Stage 09.1 sheet: key plan (L03 slab outline), general notes and
  a revision table (title-block revision P1 -> P2).

The 3D model, the Stage 09.1 drawing geometry and all element IDs are not changed.

Build:
    blender -b HORIZON_BC_STAGE_09_1.blend --python-exit-code 1 -P horizon_bc_stage9_2_drawing_animation.py -- \
        [--out PATH] [--reports DIR]
Local preview of the saved file (nothing is saved):
    blender -b HORIZON_BC_STAGE_09_2_REV2.blend --python-exit-code 1 -P horizon_bc_stage9_2_drawing_animation.py -- \
        --render DIR [--samples N] [--res W H] [--bench] [--frames A B]
"""

import contextlib
import heapq
import importlib
import json
import math
import os
import shutil
import subprocess
import sys
import time
from collections import OrderedDict

import bpy
import numpy as np
from mathutils import kdtree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
s91 = importlib.import_module("horizon_bc_stage9_1_technical_drawing")
p8 = importlib.import_module("horizon_bc_stage8_statistics")
p4, p5 = s91.p4, s91.p5

STAGE, REVISION = "9.2", 2
FPS, F_START, F_END, PROJECT_END = 60, 1, 600, 2400
RES = (1920, 1080)
COLL, CAM, HUD, LBL = "S92_ANIMATION", "CAM_S92_DRAWING", "S92_HUD", "S92_LABELS"
SHEET_ADD = "DWG_S92_SHEET_ADD"
REPORT_DIR = "HBC_Stage9_2_Reports"
TXT_J = "HBC_Stage9_2_Animation.json"
DEFAULT_OUT = os.path.join("..", "HBC_Stage9_2_Deliverables", "HORIZON_BC_STAGE_09_2_REV2.blend")
REFERENCE = "ScreenRecording_12-11-2026_19-26-20_1.mp4"
MP4 = "HBC_S92_REV2_preview_1920x1080_60fps.mp4"
CONTACT = "HBC_S92_REV2_contact_sheet.png"
STILLS = [("HBC_S92_REV2_01_1s_f060.png", 60), ("HBC_S92_REV2_02_3s_f180.png", 180),
          ("HBC_S92_REV2_03_5s_f300.png", 300), ("HBC_S92_REV2_04_7s_f420.png", 420),
          ("HBC_S92_REV2_05_9s_f540.png", 540), ("HBC_S92_REV2_06_final_f600.png", 600)]
DISCLAIMER = ("AI-assisted conceptual BIM/MEP visualization - NOT for construction and not certified. Animated "
              "presentation of the Stage 09.1 drawing; counters show model quantities of level L03 only.")
FONT_DIR = os.path.join(os.environ.get("WINDIR", "C:/Windows"), "Fonts")
FONT_REG, FONT_BOLD = os.path.join(FONT_DIR, "arial.ttf"), os.path.join(FONT_DIR, "arialbd.ttf")

MEP = ["HVAC", "HEATING", "COOLING", "FCU", "COLD_WATER", "HOT_WATER", "RECIRCULATION", "DRAINAGE", "RAINWATER",
       "SANITARY", "FIRE", "ELECTRICAL", "LIGHTING"]
SYSTEM_LAYERS = ["HVAC", "HEATING", "COOLING", "COLD_WATER", "HOT_WATER", "RECIRCULATION", "DRAINAGE", "RAINWATER",
                 "FIRE", "ELECTRICAL", "LIGHTING"]
# five discipline groups (labels, panel) over the eleven engineering systems; colour = Stage 09.1 drawing material
DISCIPLINES = OrderedDict([
    ("HVAC", (["HVAC"], "DWG_SA")),
    ("HEATING & COOLING", (["HEATING", "COOLING", "FCU"], "DWG_HWF")),
    ("PLUMBING", (["COLD_WATER", "HOT_WATER", "RECIRCULATION", "DRAINAGE", "RAINWATER", "SANITARY"], "DWG_DCW")),
    ("FIRE PROTECTION", (["FIRE"], "DWG_SPR")),
    ("ELECTRICAL", (["ELECTRICAL", "LIGHTING"], "DWG_ELP"))])
DISC_OF = {n: k for k, (lays, _m) in enumerate(DISCIPLINES.values()) for n in lays}

# ---- network growth ---------------------------------------------------------------------------------------------
TREE_LAYERS = {"HVAC", "HEATING", "COOLING", "FCU"}  # parent chain stored on the source objects
HOSTS = {"SANITARY": ("COLD_WATER", "HOT_WATER", "DRAINAGE"), "LIGHTING": ("ELECTRICAL",)}
TERMINALS = {"Sprinkler", "Plumbing Fixture", "Air Terminal", "Lighting Fixture", "Mechanical Equipment",
             "Electrical Equipment", "Terminal Unit", "Pipe Accessory", "Duct Accessory"}
LINEAR_CATS = {"Pipe", "Duct", "Duct Fitting", "Pipe Assembly", "Cable Tray", "Busbar Trunking"}
TOUCH, ATTACH, BLOB_DIAG = 0.05, 2.5, 0.4   # m
POP = 10.0                                    # frames for a fitting / terminal / glyph to scale in
ENTER_DELAY, MID_SLACK, MID_MAX, EXIT_MARGIN, OPEN_HI, TAU_MIN = 10, 20, 150, 45, 90, -300  # frames (windows, plan_growth)
DEADLINE, ANNO_TYPE, ANNO_FROM, ANNO_SPREAD = 520, 18, 492, 30  # frames (tags type in during the pull-back)
V_LAYER = {"HVAC": 0.16, "HEATING": 0.16, "COOLING": 0.16, "FCU": 0.16, "FIRE": 0.16, "ELECTRICAL": 0.12,
           "LIGHTING": 0.16, "COLD_WATER": 0.08, "HOT_WATER": 0.08, "RECIRCULATION": 0.08, "DRAINAGE": 0.08,
           "RAINWATER": 0.08, "SANITARY": 0.08}  # m per frame (x 60 = m/s) where the camera looks
BOOST = 2.5                                   # faster drawing of parts the camera does not fly over

# ---- camera (sheet uv: u right, v up; ortho = frame width in m) ---------------------------------------------------
CAM_PATH = [(0.0, (-25.0, -18.5)), (1.8, (-17.0, -19.5)), (3.6, (-5.0, -18.0)), (5.0, (0.0, -4.0)),
            (6.3, (4.0, 12.0)), (7.7, (18.0, 19.0))]   # s: south wing end -> south wing -> core -> north wing
CAM_ZOOM = [(0.0, 29.0), (1.8, 30.0), (3.6, 31.0), (5.0, 28.0), (6.3, 32.0), (7.1, 34.0)]
PULL_END = 9.3                                 # s: full sheet reached, hold to 10 s
FLIGHT_END = int(CAM_PATH[-1][0] * FPS) + 1    # last frame before the pull-back
MARKERS = [("S92_START", 1), ("S92_PULLBACK", 427), ("S92_HOLD", 559), ("S92_END", F_END), ("S93_START", F_END + 1)]
SAMPLE_FRAMES = [1, 60, 120, 180, 240, 300, 360, 420, 480, 540, 600]
CONTRAST = {"RA": "#6fb0ea"}  # return-air ductwork and its tags (09.1: #95cbf3, pale on white); fill follows

# ---- screen overlays (px of the 1920x1080 frame, y down) ---------------------------------------------------------
HUD_COL = {"S92_PANEL": "#161b21", "S92_TEXT": "#ffffff", "S92_TEXT2": "#c9d2da", "S92_TEXT3": "#8d99a5"}
PANEL_X0, PANEL_Y0, PANEL_PAD, PANEL_MAX_X1 = 32, 30, 14, 468
LINE1 = "5 MEP DISCIPLINES  |  # ELEMENTS DRAWN"
LINE2 = "HVAC  \u2022  HYDRONICS  \u2022  PLUMBING  \u2022  FIRE  \u2022  ELECTRICAL"
LINE3 = "LEVEL 03  \u00b7  11 ENGINEERING SYSTEMS  \u00b7  UNIQUE ELEMENT IDS"
LBL_CAP, LBL_PAD, LBL_H, LBL_DX, LBL_DY, LBL_VMAX = 11.0, 8.0, 24.0, 12.0, 20.0, 0.25
SAFE = (24.0, 24.0, RES[0] - 24.0, RES[1] - 24.0)


# =============================================================================
# 1. SMALL HELPERS
# =============================================================================
def nx(px):
    return (px - RES[0] / 2) / RES[0]


def ny(py):
    return (RES[1] / 2 - py) / RES[0]


def node_tree(m):
    if m.node_tree is None:
        with contextlib.suppress(AttributeError):  # use_nodes is deprecated in Blender 5.x
            m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    return nt


def material(name, hexc):
    c = s91.hex_lin(hexc)
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = (*c, 1.0)
    nt = node_tree(m)
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*c, 1.0)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(em.outputs[0], out.inputs["Surface"])
    m["HBC_S92"] = True
    return m


def alpha_material(name, c):
    """Emission colour faded by the custom property 'alpha' of the object (keyframed per label)."""
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = (*c, 1.0)
    nt = node_tree(m)
    em, tr = nt.nodes.new("ShaderNodeEmission"), nt.nodes.new("ShaderNodeBsdfTransparent")
    em.inputs["Color"].default_value = (*c, 1.0)
    at = nt.nodes.new("ShaderNodeAttribute")
    at.attribute_type, at.attribute_name = "OBJECT", "alpha"
    mx, out = nt.nodes.new("ShaderNodeMixShader"), nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(at.outputs["Fac"], mx.inputs[0])
    nt.links.new(tr.outputs[0], mx.inputs[1])
    nt.links.new(em.outputs[0], mx.inputs[2])
    nt.links.new(mx.outputs[0], out.inputs["Surface"])
    with contextlib.suppress(AttributeError, TypeError):
        m.surface_render_method = "BLENDED"
    m["HBC_S92"] = True
    return m


def recolour(m, c):
    m.diffuse_color = (*c, 1.0)
    for n in m.node_tree.nodes:
        if n.type == "EMISSION":
            n.inputs["Color"].default_value = (*c, 1.0)


def fcurves(idb):
    ad = idb.animation_data
    if ad is None or ad.action is None:
        return []
    act = ad.action
    try:
        from bpy_extras import anim_utils
        cb = anim_utils.action_get_channelbag_for_slot(act, ad.action_slot)
        return list(cb.fcurves) if cb else []
    except (ImportError, AttributeError):
        return list(act.fcurves)


def fcurve(idb, path, index=0):
    return next(fc for fc in fcurves(idb) if fc.data_path == path and fc.array_index == index)


def shape(fc, interp):
    for kp in fc.keyframe_points:
        kp.interpolation = interp
        if interp == "BEZIER":
            kp.handle_left_type = kp.handle_right_type = "AUTO_CLAMPED"
    fc.extrapolation = "CONSTANT"
    fc.update()


def in_path(mod, ident):
    return f'modifiers["{mod.name}"].properties.inputs.{ident}.value'


def key_series(ob, mod, ident, series):
    """Constant keyframes on a geometry-nodes input wherever the value changes (series: frame -> value)."""
    last = None
    for f, v in series:
        if v != last:
            s91.set_input(mod, ident, v)
            ob.keyframe_insert(in_path(mod, ident), frame=f)
            last = v
    fc = fcurve(ob, in_path(mod, ident))
    shape(fc, "CONSTANT")
    return len(fc.keyframe_points)


def contrast_with_white(c):
    lum = 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
    return 1.05 / (lum + 0.05)


def label_colour(c, target=4.0):
    """Discipline colour darkened (same hue) until white text on it reaches the target contrast ratio."""
    k = 0.0
    while contrast_with_white(s91.shade(c, 1.0 - k)) < target and k < 0.8:
        k += 0.02
    return s91.shade(c, 1.0 - k), round(k, 2)


# =============================================================================
# 2. ELEMENT DATA (Stage 09.1 index + source objects)
# =============================================================================
EL_LEN_TYPES = ("Cable Tray Run (Perforated 300x100)", "Vertical Cable Ladder 400 (ICT riser)",
                "Vertical Cable Ladder 500 (ELEC riser)", "Rising Busbar Trunking 1600 A",
                "Busbar Trunking Run 1600 A (MSB to ELEC riser)")


def net_length(ob, g):
    _i, cat, typ, _s, length = p8.record(ob, g)
    if g == "MEP_HVAC":
        return length if cat == "Duct" else 0.0
    if g in ("MEP_HYDRONIC", "MEP_PLUMBING"):
        return length if cat == "Pipe" else 0.0
    if g == "MEP_FIRE":
        return length if cat in ("Pipe", "Pipe Assembly") else 0.0
    if g == "MEP_ELECTRICAL":
        return length if typ in EL_LEN_TYPES else 0.0
    return 0.0


def element_data(idx):
    E = []
    for k, rec in enumerate(idx):
        ob = bpy.data.objects[rec["object"]]
        g = ob["HBC_VIS_GROUP"]
        _i, cat, typ, _s, _l = p8.record(ob, g)
        E.append({"k": k, "id": rec["id"], "layer": rec["layer"], "cat": cat or "", "typ": typ or "",
                  "bb": s91.bbw(ob), "parent": ob.get("HYD_parent") or ob.get("HVAC_parent"),
                  "len": net_length(ob, g)})
    return E


def model_lengths():
    """Stage 08 method on the whole model (cross-check) and on all L03 elements (drawn or not)."""
    tot, l03 = 0.0, 0.0
    for ob in bpy.data.objects:
        g = ob.get("HBC_VIS_GROUP")
        if g in p8.SYSTEMS:
            v = net_length(ob, g)
            tot += v
            if ob.get("HBC_VIS_LEVEL") == s91.LEVEL:
                l03 += v
    return tot, l03


def parent_map():
    pm = {}
    for ob in bpy.data.objects:
        if ob.get("HBC_VIS_LEVEL") != s91.LEVEL:
            continue
        i = ob.get("HYD_id") or ob.get("HVAC_id")
        if i:
            pm[i] = ob.get("HYD_parent") or ob.get("HVAC_parent")
    return pm


def face_arrays(ob, *names):
    me, nf = ob.data, len(ob.data.polygons)
    out = []
    for nm in names:
        a = me.attributes[nm]
        arr = np.empty(nf, dtype=np.int32 if a.data_type == "INT" else np.float32)
        a.data.foreach_get("value", arr)
        out.append(arr)
    return out


def uv_of(xy):
    xy = np.asarray(xy, dtype=float)
    return np.stack([s91.CY - xy[..., 1], xy[..., 0] - s91.CX], axis=-1)


# =============================================================================
# 3. CAMERA PATH (C2 spline for the centre, monotone log zoom, pull-back tied to the zoom)
# =============================================================================
def clamped_spline(ts, ys, d0=0.0, d1=0.0):
    t, y = np.asarray(ts, float), np.asarray(ys, float)
    n, h = len(t), np.diff(t)
    A, r = np.zeros((n, n)), np.zeros(n)
    A[0, :2], r[0] = (2 * h[0], h[0]), 6 * ((y[1] - y[0]) / h[0] - d0)
    A[-1, -2:], r[-1] = (h[-1], 2 * h[-1]), 6 * (d1 - (y[-1] - y[-2]) / h[-1])
    for i in range(1, n - 1):
        A[i, i - 1:i + 2] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]
        r[i] = 6 * ((y[i + 1] - y[i]) / h[i] - (y[i] - y[i - 1]) / h[i - 1])
    M = np.linalg.solve(A, r)

    def f(x):
        x = np.clip(np.asarray(x, float), t[0], t[-1])
        i = np.clip(np.searchsorted(t, x) - 1, 0, n - 2)
        a, b, hi = t[i + 1] - x, x - t[i], h[i]
        return ((M[i] * a ** 3 + M[i + 1] * b ** 3) / (6 * hi) + (y[i] / hi - M[i] * hi / 6) * a
                + (y[i + 1] / hi - M[i + 1] * hi / 6) * b)
    return f


def pchip(ts, ys):
    """Monotone cubic (Fritsch-Carlson), zero slope at both ends: no overshoot."""
    t, y = np.asarray(ts, float), np.asarray(ys, float)
    h = np.diff(t)
    dl = np.diff(y) / h
    d = np.zeros(len(t))
    for i in range(1, len(t) - 1):
        if dl[i - 1] * dl[i] > 0:
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            d[i] = (w1 + w2) / (w1 / dl[i - 1] + w2 / dl[i])

    def f(x):
        x = np.clip(np.asarray(x, float), t[0], t[-1])
        i = np.clip(np.searchsorted(t, x) - 1, 0, len(t) - 2)
        s = (x - t[i]) / h[i]
        return ((2 * s ** 3 - 3 * s ** 2 + 1) * y[i] + (s ** 3 - 2 * s ** 2 + s) * h[i] * d[i]
                + (-2 * s ** 3 + 3 * s ** 2) * y[i + 1] + (s ** 3 - s ** 2) * h[i] * d[i + 1])
    return f


def camera_series(frames, full_uv, full_o):
    """Per frame: sheet-uv centre and ortho width. Frame 1 = 0 s."""
    t = (np.asarray(frames, float) - 1.0) / FPS
    ts = [p[0] for p in CAM_PATH]
    fu = clamped_spline(ts, [p[1][0] for p in CAM_PATH])
    fv = clamped_spline(ts, [p[1][1] for p in CAM_PATH])
    lz = pchip([z[0] for z in CAM_ZOOM] + [PULL_END], [math.log(z[1]) for z in CAM_ZOOM] + [math.log(full_o)])
    u, v, lo = fu(t), fv(t), lz(t)
    te = CAM_PATH[-1][0]
    le, lf = float(lz(te)), math.log(full_o)
    p = np.clip((lo - le) / (lf - le), 0.0, 1.0)
    g = p * p * (3 - 2 * p)                     # zero speed at both ends of the pull-back
    ue, ve = CAM_PATH[-1][1]
    after = t > te
    u = np.where(after, ue + (full_uv[0] - ue) * g, u)
    v = np.where(after, ve + (full_uv[1] - ve) * g, v)
    return np.stack([u, v, np.exp(lo)], axis=1)


def make_camera(coll, full, cs):
    cd = bpy.data.cameras.new(CAM)
    cd.type, cd.clip_start, cd.clip_end, cd.sensor_fit = "ORTHO", 1.0, 150.0, "AUTO"
    cam = bpy.data.objects.new(CAM, cd)
    coll.objects.link(cam)
    mw = p5.world_matrix(full)
    cam.rotation_euler = mw.to_euler()
    z = mw.translation.z
    for k, f in enumerate(range(F_START, F_END + 1)):
        u, v, o = cs[k]
        x, y = s91.s2w(u, v)
        cam.location = (x, y, z)
        cam.keyframe_insert("location", frame=f)
        cd.ortho_scale = o
        cd.keyframe_insert("ortho_scale", frame=f)
    for fc in fcurves(cam) + fcurves(cd):
        shape(fc, "BEZIER")
    return cam


def camera_checks(cs, J91):
    fr = J91["sheet"]["frame_uv"]
    u, v, o = cs[:, 0], cs[:, 1], cs[:, 2]
    hw, hh = o / 2, o * RES[1] / RES[0] / 2
    inside = (u - hw >= fr[0] - 0.02) & (u + hw <= fr[2] + 0.02) & (v - hh >= fr[1] - 0.02) & (v + hh <= fr[3] + 0.02)
    sp = np.hypot(np.diff(u), np.diff(v)) / o[1:] * FPS
    zr = np.abs(np.diff(np.log(o))) * FPS
    acc = np.abs(np.diff(sp)) * FPS
    return {"view_inside_sheet_all_frames": bool(inside.all()),
            "max_pan_speed_frame_widths_per_s": round(float(sp.max()), 3),
            "mean_pan_speed_frame_widths_per_s_0_7s": round(float(sp[:420].mean()), 3),
            "max_zoom_rate_log_per_s": round(float(zr.max()), 3),
            "max_pan_acceleration_frame_widths_per_s2": round(float(acc.max()), 3),
            "frames_without_motion_before_hold": int(((sp[:557] < 0.004) & (zr[:557] < 0.004)).sum())}


def arrival(lo, hi, cs):
    """Per element box (uv), flight frames only: first frame it is in the view (t_enter), well inside it (within 60 %
    of the half-frame around the centre, t_mid) and last frame in the view (t_exit); seen = it gets well inside;
    otherwise t_enter = t_mid = frame of closest approach."""
    c = cs[:FLIGHT_END]

    def inside(k):
        hw = k * c[:, 2]
        hh = hw * RES[1] / RES[0]
        return ((lo[:, 0, None] <= c[None, :, 0] + hw) & (hi[:, 0, None] >= c[None, :, 0] - hw)
                & (lo[:, 1, None] <= c[None, :, 1] + hh) & (hi[:, 1, None] >= c[None, :, 1] - hh))

    ent, mid = inside(0.5), inside(0.30)
    seen = mid.any(axis=1)
    m = (lo + hi) / 2
    close = np.argmin(np.hypot(m[:, 0, None] - c[None, :, 0], m[:, 1, None] - c[None, :, 1]), axis=1) + F_START
    t_enter = np.where(ent.any(axis=1), np.argmax(ent, axis=1) + F_START, close).astype(float)
    t_mid = np.where(seen, np.argmax(mid, axis=1) + F_START, close).astype(float)
    t_exit = (len(c) - 1 - np.argmax(ent[:, ::-1], axis=1) + F_START).astype(float)  # last flight frame in view
    return t_enter, t_mid, t_exit, seen


# =============================================================================
# 4. DRAWING GEOMETRY PER ELEMENT (spines = straight runs that grow, blobs = pieces that scale in)
# =============================================================================
def layer_mesh(ob):
    if not np.allclose(np.array(ob.matrix_world), np.eye(4)):
        raise RuntimeError(f"{ob.name}: identity transform expected (Stage 09.1 drawing layer)")
    me = ob.data
    nv, nf, nl = len(me.vertices), len(me.polygons), len(me.loops)
    co = np.empty(nv * 3, np.float32)
    me.vertices.foreach_get("co", co)
    ls, lt, lv = np.empty(nf, np.int32), np.empty(nf, np.int32), np.empty(nl, np.int32)
    me.polygons.foreach_get("loop_start", ls)
    me.polygons.foreach_get("loop_total", lt)
    me.loops.foreach_get("vertex_index", lv)
    P = co.reshape(-1, 3)[lv, :2].astype(float)
    cen = np.add.reduceat(P, ls, axis=0) / lt[:, None]
    seg, sa, sb, sw = np.zeros(nf, bool), np.zeros((nf, 2)), np.zeros((nf, 2)), np.zeros(nf)
    q = np.nonzero(lt == 4)[0]
    if len(q):
        i0 = ls[q]
        p0, p1, p2, p3 = P[i0], P[i0 + 1], P[i0 + 2], P[i0 + 3]
        l01, l12 = np.linalg.norm(p1 - p0, axis=1), np.linalg.norm(p2 - p1, axis=1)
        seg[q] = (l01 >= 1.8 * l12) & (l01 >= 0.15)
        sa[q], sb[q], sw[q] = (p0 + p3) / 2, (p1 + p2) / 2, l12
    return {"ob": ob, "P": P, "ls": ls, "lt": lt, "cen": cen, "seg": seg, "sa": sa, "sb": sb, "sw": sw,
            "ei": face_arrays(ob, "elem_idx")[0]}


def seg_dist(p, a, b):
    """Distance of point p to segments a-b (arrays) and the clamped coordinate along each."""
    ab = b - a
    L = np.maximum(np.linalg.norm(ab, axis=1), 1e-9)
    d = ab / L[:, None]
    t = np.clip(((p - a) * d).sum(axis=1), 0.0, L)
    return np.linalg.norm(p - (a + d * t[:, None]), axis=1), t


def element_geo(e, fidx, Lm):
    P, ls, lt, cen = Lm["P"], Lm["ls"], Lm["lt"], Lm["cen"]
    corners = np.concatenate([np.arange(ls[f], ls[f] + lt[f]) for f in fidx])
    V = np.unique(np.round(P[corners], 4), axis=0)
    lo, hi = V.min(axis=0), V.max(axis=0)
    g = {"faces": fidx, "c": (lo + hi) / 2, "V": V[:: max(1, -(-len(V) // 400))], "blob": True}
    if e["cat"] not in LINEAR_CATS or math.hypot(*(hi - lo)) < BLOB_DIAG:
        return g
    s = [f for f in fidx if Lm["seg"][f]]
    if s:
        w = Lm["sw"][s]
        main = [f for f, wi in zip(s, w, strict=True) if wi >= 0.7 * w.max()]
        a, b, sw = Lm["sa"][main], Lm["sb"][main], Lm["sw"][main]
    else:  # footprint triangles (cable trays): one spine along the principal axis
        c = V.mean(axis=0)
        _u, _s, vt = np.linalg.svd(V - c, full_matrices=False)
        d = vt[0]
        pr, pq = (V - c) @ d, (V - c) @ np.array([-d[1], d[0]])
        if np.ptp(pr) < 3 * max(np.ptp(pq), 0.05):
            return g
        main = []
        a, b, sw = (c + pr.min() * d)[None], (c + pr.max() * d)[None], np.array([np.ptp(pq)])
    m = len(a)
    nodes = np.vstack([a, b])
    tol = max(0.5 * float(sw.max()) + 0.12, 0.36)
    adj = [[] for _ in range(2 * m)]
    for i in range(m):
        Li = float(np.linalg.norm(b[i] - a[i]))
        adj[i].append((m + i, Li))
        adj[m + i].append((i, Li))
    dd = np.linalg.norm(nodes[:, None] - nodes[None], axis=2)
    for i, j in zip(*np.nonzero(np.triu(dd <= tol, 1)), strict=True):
        if j != i + m:
            adj[i].append((int(j), float(dd[i, j])))
            adj[j].append((int(i), float(dd[i, j])))
    fsp = np.full(len(fidx), -1, int)
    mi = {f: k for k, f in enumerate(main)}
    for j, f in enumerate(fidx):
        if f in mi:
            fsp[j] = mi[f]
        else:
            dist, _t = seg_dist(cen[f], a, b)
            k = int(np.argmin(dist))
            if dist[k] <= sw[k] / 2 + 0.3:
                fsp[j] = k
    g.update({"blob": False, "a": a, "b": b, "nodes": nodes, "adj": adj, "fsp": fsp,
              "main": np.array([f in mi or not main for f in fidx])})
    return g


def internal(g, p0):
    """Route distances inside one element from its entry point p0; returns per-spine near end, direction, offset."""
    nodes, adj = g["nodes"], g["adj"]
    n = len(nodes)
    eu = np.linalg.norm(nodes - p0, axis=1)
    D, done = np.full(n, np.inf), np.zeros(n, bool)
    while not done.all():
        j = int(np.argmin(np.where(done, np.inf, eu)))
        D[j] = min(D[j], eu[j])
        heap = [(D[j], j)]
        while heap:
            d0, a = heapq.heappop(heap)
            if done[a] or d0 > D[a]:
                continue
            done[a] = True
            for b, w in adj[a]:
                if d0 + w < D[b]:
                    D[b] = d0 + w
                    heapq.heappush(heap, (D[b], b))
    m = len(g["a"])
    da, db = D[:m], D[m:]
    near = np.where((da <= db)[:, None], g["a"], g["b"])
    far = np.where((da <= db)[:, None], g["b"], g["a"])
    L = np.maximum(np.linalg.norm(far - near, axis=1), 1e-9)
    return near, (far - near) / L[:, None], np.minimum(da, db), L


def d_at(g, st, pts):
    """Route distance from the element entry to the points (min over spines: offset + along + perpendicular)."""
    if g["blob"]:
        return np.zeros(len(pts))
    near, d, off, L = st
    out = np.full(len(pts), np.inf)
    for i in range(len(near)):
        t = np.clip((pts - near[i]) @ d[i], 0.0, L[i])
        perp = np.linalg.norm(pts - (near[i] + d[i] * t[:, None]), axis=1)
        out = np.minimum(out, off[i] + t + perp)
    return out


def closest_pair(A, B):
    d2 = ((A[:, None, :] - B[None, :, :]) ** 2).sum(axis=2)
    i, j = np.unravel_index(int(np.argmin(d2)), d2.shape)
    return A[i], B[j], float(math.sqrt(d2[i, j]))


def network_graph(E, G, pm):
    """Edges between drawn elements: stored parent chains, touching 3D boxes, terminals and fixtures on hosts."""
    by_layer = OrderedDict((n, [e["k"] for e in E if e["layer"] == n]) for n in MEP)
    pos = {e["id"]: e["k"] for e in E}
    pairs, roots, kinds = set(), [], {"parent": 0, "touch": 0, "terminal": 0, "host": 0}

    def add(a, b, kind):
        if a != b and (min(a, b), max(a, b)) not in pairs:
            pairs.add((min(a, b), max(a, b)))
            kinds[kind] += 1

    for n, ks in by_layer.items():
        if not ks:
            continue
        bb = np.array([E[k]["bb"] for k in ks], dtype=float)
        if n in TREE_LAYERS:
            for k in ks:
                p, hops = E[k]["parent"], 0
                while p and p not in pos and hops < 40:
                    p, hops = pm.get(p), hops + 1
                if p in pos:
                    add(k, pos[p], "parent")
                elif n != "FCU":
                    roots.append(k)
        elif n not in HOSTS:
            lo, hi = bb[:, :3] - TOUCH, bb[:, 3:] + TOUCH
            ov = np.all((lo[:, None, :] <= hi[None, :, :]) & (lo[None, :, :] <= hi[:, None, :]), axis=2)
            for a, b in zip(*np.nonzero(np.triu(ov, 1)), strict=True):
                add(ks[a], ks[b], "touch")
            d = bb[:, 3:] - bb[:, :3]
            roots += [ks[j] for j in range(len(ks)) if d[j, 2] > s91.RISER_MIN and max(d[j, 0], d[j, 1]) < 0.8]
    linked = {k for p in pairs for k in p}
    for n, ks in by_layer.items():
        net = [k for k in ks if k in linked]
        if n in HOSTS or not net:
            continue
        cn = np.array([G[k]["c"] for k in net])
        for k in ks:
            if k not in linked and E[k]["cat"] in TERMINALS:
                dd = np.linalg.norm(cn - G[k]["c"], axis=1)
                j = int(np.argmin(dd))
                if dd[j] <= ATTACH:
                    add(k, net[j], "terminal")
    for n, hosts in HOSTS.items():
        cand = [k for h in hosts for k in by_layer[h]]
        if not cand:
            continue
        for k in by_layer[n]:
            best = min(cand, key=lambda h, k=k: float(np.min(np.linalg.norm(G[h]["V"] - G[k]["c"], axis=1))))
            add(k, best, "host")
    adj = {e["k"]: [] for e in E}
    for a, b in sorted(pairs):
        ja, jb, gap = closest_pair(G[a]["V"], G[b]["V"])
        adj[a].append((b, ja, jb, gap))
        adj[b].append((a, jb, ja, gap))
    return adj, sorted(set(roots)), kinds


def schedule(E, G, adj, roots, tau_root, gate, ve):
    """Time-domain multi-source Dijkstra: entry frame, entry point and predecessor of every element.

    An element starts when the drawn route of a neighbour reaches the junction, but not before its gate frame."""
    n = len(E)
    T, P0, src, pred = np.full(n, np.inf), [None] * n, ["network"] * n, np.full(n, -1)
    heap = []
    for k in roots:
        T[k], P0[k], src[k] = tau_root[k], G[k]["c"], "source"
        heap.append((T[k], k))
    heapq.heapify(heap)
    done, state = np.zeros(n, bool), [None] * n
    while heap:
        t0, a = heapq.heappop(heap)
        if done[a] or t0 > T[a]:
            continue
        done[a] = True
        ga = G[a]
        state[a] = None if ga["blob"] else internal(ga, P0[a])
        for b, ja, jb, gap in adj[a]:
            if done[b]:
                continue
            tb = max(t0 + float(d_at(ga, state[a], ja[None])[0]) / ve[a] + min(gap / ve[b], 24.0), gate[b])
            if tb < T[b]:
                T[b], P0[b], src[b], pred[b] = tb, jb, "network", a
                heapq.heappush(heap, (tb, b))
    return T, P0, state, src, pred


def face_windows(E, G, Lms, T, state, ve):
    """Per drawing face: mode (0 grows along a spine, 1 scales in), anchor, direction, t0, speed, start frame."""
    W = {}
    for n in MEP:
        Lm = Lms[n]
        nf = len(Lm["ls"])
        W[n] = {"mode": np.ones(nf, int), "A": np.zeros((nf, 2)), "d": np.zeros((nf, 2)), "t0": np.zeros(nf),
                "v": np.zeros(nf), "ta": np.full(nf, np.nan), "c": Lm["cen"].copy(), "main": np.zeros(nf, bool),
                "k": Lm["ei"].copy()}
    for e in E:
        k, g = e["k"], G[e["k"]]
        w, f = W[e["layer"]], g["faces"]
        w["v"][f] = ve[k]
        if g["blob"]:
            w["ta"][f], w["c"][f] = T[k], g["c"]
            continue
        near, d, off, _L = state[k]
        sp = g["fsp"]
        on = sp >= 0
        fs = f[on]
        w["mode"][fs], w["A"][fs], w["d"][fs] = 0, near[sp[on]], d[sp[on]]
        w["t0"][fs] = T[k] + off[sp[on]] / ve[k]
        w["main"][fs] = g["main"][on]
        fb = f[~on]
        if len(fb):
            w["ta"][fb] = T[k] + d_at(g, state[k], Lms[e["layer"]]["cen"][fb]) / ve[k]
    return W


def finish_windows(Lms, W):
    """Corner projections -> start / end frame of every face; faces without element follow their neighbours."""
    for n in MEP:
        Lm, w = Lms[n], W[n]
        P, ls, lt = Lm["P"], Lm["ls"], Lm["lt"]
        rep = np.repeat(np.arange(len(ls)), lt)
        proj = ((P - w["A"][rep]) * w["d"][rep]).sum(axis=1)
        pmin, pmax = np.minimum.reduceat(proj, ls), np.maximum.reduceat(proj, ls)
        sp = w["mode"] == 0
        w["proj"], w["pmin"], w["pmax"] = proj, pmin, pmax
        w["ta"] = np.where(sp, w["t0"] + np.maximum(pmin, 0.0) / w["v"], w["ta"])
        w["te"] = np.where(sp, w["t0"] + pmax / w["v"], w["ta"] + POP)
        orphan = np.isnan(w["ta"])
        if orphan.any():
            ok = np.nonzero(~orphan)[0]
            kd = kdtree.KDTree(len(ok))
            for i, f in enumerate(ok):
                kd.insert((*Lm["cen"][f], 0.0), i)
            kd.balance()
            for f in np.nonzero(orphan)[0]:
                _co, i, _d = kd.find((*Lm["cen"][f], 0.0))
                w["ta"][f] = w["te"][ok[i]] + 4.0
                w["te"][f] = w["ta"][f] + POP
        w["orphans"] = int(orphan.sum())


def plan_growth(E, G, Lms, adj, roots, cs):
    """Drawing follows the camera along the connected networks.

    Every element has a window: not before it enters the view (lo), started by the time it is well inside (hi).
    The opening view has no lower bound and is drawn from its risers during the first 1.5 s; parts the camera does
    not fly over are drawn faster around its closest approach. The upper bounds are moved upstream along the
    network (pass 1 forest, children first) and every source starts at its bound; an element starts at
    max(lo, the drawn route of its neighbour reaches the junction)."""
    V = [uv_of(G[e["k"]]["V"]) for e in E]
    lo_b, hi_b = np.array([x.min(axis=0) for x in V]), np.array([x.max(axis=0) for x in V])
    t_enter, t_mid, t_exit, seen = arrival(lo_b, hi_b, cs)
    opening = seen & (t_enter <= F_START)
    g_lo = np.where(opening, -np.inf, np.where(seen, np.minimum(t_enter + ENTER_DELAY, t_mid), t_mid - 60.0))
    in_view = np.clip(t_exit - EXIT_MARGIN, t_mid + MID_SLACK, t_mid + MID_MAX)  # drawn before it leaves the view
    g_hi = np.where(opening, np.maximum(in_view, F_START + OPEN_HI),
                    np.where(seen, in_view, np.minimum(t_mid + 30.0, FLIGHT_END - 20.0)))
    # connected parts without a source start at their element the camera reaches first
    comp, rs, seeds = np.full(len(E), -1), set(roots), []
    for s in range(len(E)):
        if comp[s] >= 0:
            continue
        comp[s], todo, part = s, [s], [s]
        while todo:
            a = todo.pop()
            for b, *_r in adj[a]:
                if comp[b] < 0:
                    comp[b] = s
                    todo.append(b)
                    part.append(b)
        if not rs.intersection(part):
            seeds.append(min(part, key=lambda k: g_hi[k]))
    sources = sorted(rs) + seeds
    speed = dict(V_LAYER)
    hist = []
    for _it in range(3):
        ve = np.array([speed[e["layer"]] * (1.0 if seen[e["k"]] else BOOST) for e in E])
        T1, _p, _s, _src, pred = schedule(E, G, adj, sources, dict.fromkeys(sources, 0.0),
                                          np.full(len(E), -np.inf), ve)
        h2 = g_hi.copy()
        for k in np.argsort(-T1):
            p = pred[k]
            if p >= 0:
                h2[p] = min(h2[p], h2[k] - (T1[k] - T1[p]))
        h2 = np.maximum(h2, TAU_MIN)
        l2 = np.minimum(g_lo, h2)  # an element upstream of a branch may have to start before it is in view
        T, P0, state, src, _pred = schedule(E, G, adj, sources, {k: float(h2[k]) for k in sources}, l2, ve)
        W = face_windows(E, G, Lms, T, state, ve)
        finish_windows(Lms, W)
        fin = {n: float(W[n]["te"].max()) for n in MEP}
        start = {n: float(min(T[e["k"]] for e in E if e["layer"] == n)) for n in MEP}
        hist.append({n: round(fin[n], 1) for n in MEP})
        late = [n for n in V_LAYER if fin[n] > DEADLINE]
        if not late:
            break
        for n in late:
            speed[n] *= 1.25
    late_s = T - g_hi
    return T, P0, state, src, W, speed, {
        "finish_by_iteration": hist, "start": start, "finish": fin, "seeded_parts": len(seeds),
        "seen": int(seen.sum()), "opening": int(opening.sum()),
        "start_minus_window_end_frames": {"p50": round(float(np.percentile(late_s, 50)), 1),
                                          "p90": round(float(np.percentile(late_s, 90)), 1),
                                          "max": round(float(late_s.max()), 1)},
        "started_after_window": int((late_s > 0.5).sum())}


def anno_windows(ob, Lm, W):
    """Annotation tags (09.1 groups by reveal value) type in once the networks around them are drawn."""
    old, = face_arrays(ob, "reveal_t")
    cen = Lm["cen"]
    pts = np.vstack([W[n]["c"] for n in MEP])
    te = np.concatenate([W[n]["te"] for n in MEP])
    kd = kdtree.KDTree(len(pts))
    for i, p in enumerate(pts):
        kd.insert((*p, 0.0), i)
    kd.balance()
    nf = len(cen)
    ta, groups = np.zeros(nf), np.unique(old)
    info = []
    for gval in groups:
        fs = np.nonzero(old == gval)[0]
        lo, hi = cen[fs].min(axis=0) - 1.5, cen[fs].max(axis=0) + 1.5
        hits = [i for _co, i, _d in kd.find_range((*((lo + hi) / 2), 0.0), float(np.linalg.norm(hi - lo)) / 2)]
        hits = [i for i in hits if np.all(pts[i] >= lo) and np.all(pts[i] <= hi)]
        if not hits:
            _co, i, _d = kd.find((*((lo + hi) / 2), 0.0))
            hits = [i]
        info.append((float(np.percentile(te[hits], 80)), fs, int(np.argmax(hi - lo))))
    # tags are sized for the full sheet: they type in during the pull-back, in the order their networks finished
    order = sorted(range(len(info)), key=lambda i: info[i][0])
    for r, i in enumerate(order):
        t_done, fs, ax = info[i]
        t_tag = max(ANNO_FROM + ANNO_SPREAD * r / max(len(order) - 1, 1), t_done + 10.0)
        uvx = uv_of(cen[fs])[:, 0 if ax == 1 else 1]  # reading direction in the sheet (u for horizontal text)
        span = max(float(np.ptp(uvx)), 1e-6)
        ta[fs] = t_tag + ANNO_TYPE * (uvx - uvx.min()) / span
    return ta, len(groups)


# =============================================================================
# 5. GEOMETRY NODES: CONTINUOUS GROWTH FROM THE SCENE FRAME
# =============================================================================
def grow_group():
    ng = bpy.data.node_groups.new("HBC_S92_Grow", "GeometryNodeTree")
    ng.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    ng.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    N, link = ng.nodes.new, ng.links.new
    gi, go, st = N("NodeGroupInput"), N("NodeGroupOutput"), N("GeometryNodeInputSceneTime")
    frame = st.outputs["Frame"]

    def attr(name, dt="FLOAT"):
        a = N("GeometryNodeInputNamedAttribute")
        a.data_type = dt
        a.inputs["Name"].default_value = name
        return a.outputs["Attribute"]

    def mth(op, a, b, clamp=False):
        m = N("ShaderNodeMath")
        m.operation, m.use_clamp = op, clamp
        for i, x in enumerate((a, b)):
            if isinstance(x, (int, float)):
                m.inputs[i].default_value = float(x)
            else:
                link(x, m.inputs[i])
        return m.outputs[0]

    def vsc(vec, s):
        m = N("ShaderNodeVectorMath")
        m.operation = "SCALE"
        link(vec, m.inputs[0])
        link(s, m.inputs["Scale"])
        return m.outputs["Vector"]

    ta, t0, gv, pj = attr("g_ta"), attr("g_t0"), attr("g_v"), attr("g_proj")
    gd, gq = attr("g_dir", "FLOAT_VECTOR"), attr("g_vec", "FLOAT_VECTOR")
    cmp = N("FunctionNodeCompare")
    cmp.data_type, cmp.operation = "FLOAT", "LESS_THAN"
    link(frame, cmp.inputs[0])
    link(ta, cmp.inputs[1])
    dl = N("GeometryNodeDeleteGeometry")
    dl.domain = "FACE"
    link(gi.outputs[0], dl.inputs["Geometry"])
    link(cmp.outputs["Result"], dl.inputs["Selection"])
    sp = N("GeometryNodeSplitEdges")
    link(dl.outputs[0], sp.inputs[0])
    tip = mth("MULTIPLY", mth("SUBTRACT", frame, t0), gv)            # drawn length along the spine (m)
    over = mth("MULTIPLY", mth("MAXIMUM", mth("SUBTRACT", pj, tip), 0.0), -1.0)
    f = mth("DIVIDE", mth("SUBTRACT", frame, ta), POP, clamp=True)  # scale-in factor of blobs
    add = N("ShaderNodeVectorMath")
    add.operation = "ADD"
    link(vsc(gd, over), add.inputs[0])
    link(vsc(gq, mth("SUBTRACT", f, 1.0)), add.inputs[1])
    spn = N("GeometryNodeSetPosition")
    link(sp.outputs[0], spn.inputs["Geometry"])
    link(add.outputs["Vector"], spn.inputs["Offset"])
    link(spn.outputs[0], go.inputs[0])
    ng["HBC_S92"] = True
    return ng


def write_growth(ob, Lm, w, ng):
    """Corner attributes for the grow group (09.1 geometry and attributes unchanged)."""
    me, P, ls, lt = ob.data, Lm["P"], Lm["ls"], Lm["lt"]
    rep = np.repeat(np.arange(len(ls)), lt)
    sp = (w["mode"] == 0)[rep]
    z = np.zeros(len(rep))
    vals = {"g_ta": w["ta"][rep], "g_t0": np.where(sp, w["t0"][rep], 0.0), "g_v": np.where(sp, w["v"][rep], 0.0),
            "g_proj": np.where(sp, w["proj"], 0.0)}
    vecs = {"g_dir": np.stack([np.where(sp, w["d"][rep, 0], 0.0), np.where(sp, w["d"][rep, 1], 0.0), z], axis=1),
            "g_vec": np.stack([np.where(sp, 0.0, P[:, 0] - w["c"][rep, 0]),
                               np.where(sp, 0.0, P[:, 1] - w["c"][rep, 1]), z], axis=1)}
    for nm, arr in vals.items():
        me.attributes.new(nm, "FLOAT", "CORNER").data.foreach_set("value", arr.astype(np.float32))
    for nm, arr in vecs.items():
        me.attributes.new(nm, "FLOAT_VECTOR", "CORNER").data.foreach_set("vector", arr.astype(np.float32).ravel())
    me.update()
    mod = ob.modifiers.new("HBC_S92_Grow", "NODES")
    mod.node_group = ng
    return mod


# =============================================================================
# 6. TEXT, PANEL, LABELS
# =============================================================================
def glyphs(strings, path):
    s91.FONT_FILES[:] = [path]
    try:
        return s91.measure(set(strings) | {"H"})
    finally:
        s91.FONT_FILES[:] = [FONT_REG]


def text_w(T, s, cap):
    return T[s][3] * cap / T["H"][5]


def px_mesh(name, parts, mats, origin):
    """Quads and Arial glyph triangles given in pixels (y down) -> mesh in frame-width units around origin."""
    V, F, M, keys = [], [], [], list(mats)
    ox, oy = origin

    def P(x, y, z):
        return ((x - ox) / RES[0], (oy - y) / RES[0], z)

    for p in parts:
        if p[0] == "quad":
            _q, x0, y0, x1, y1, key, z = p
            i = len(V)
            V.extend([P(x0, y1, z), P(x1, y1, z), P(x1, y0, z), P(x0, y0, z)])
            F.append((i, i + 1, i + 2, i + 3))
            M.append(keys.index(key))
        else:
            _t, T, s, cap, x, y, key, z = p
            vs, tr = T[s][0], T[s][1]
            k = cap / T["H"][5]
            i = len(V)
            V.extend(P(x + gx * k, y - gy * k, z) for gx, gy in vs)
            for a, b, c in tr:
                F.append((i + a, i + b, i + c))
                M.append(keys.index(key))
    me = bpy.data.meshes.new(name)
    me.from_pydata(V, [], F)
    for m in mats.values():
        me.materials.append(m)
    me.polygons.foreach_set("material_index", M)
    me.update()
    return me


def number_group(font, template):
    """Geometry-nodes text: integer with thousands separator inserted into a template ('#')."""
    ng = bpy.data.node_groups.new("HBC_S92_PanelLine", "GeometryNodeTree")
    io = ng.interface
    io.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    ids = {nm: io.new_socket(nm, in_out="INPUT", socket_type=st).identifier
           for nm, st in (("Value", "NodeSocketFloat"), ("Size", "NodeSocketFloat"), ("Material", "NodeSocketMaterial"))}
    N, link = ng.nodes.new, ng.links.new
    gi, go = N("NodeGroupInput"), N("NodeGroupOutput")
    div = N("ShaderNodeMath")
    div.operation = "DIVIDE"
    div.inputs[1].default_value = 1000.0
    link(gi.outputs["Value"], div.inputs[0])
    vk = N("FunctionNodeValueToString")
    vk.inputs["Decimals"].default_value = 3
    link(div.outputs[0], vk.inputs["Value"])
    rp = N("FunctionNodeReplaceString")
    rp.inputs["Find"].default_value, rp.inputs["Replace"].default_value = ".", ","
    link(vk.outputs[0], rp.inputs["String"])
    vp = N("FunctionNodeValueToString")
    link(gi.outputs["Value"], vp.inputs["Value"])
    ge = N("FunctionNodeCompare")
    ge.data_type, ge.operation = "FLOAT", "GREATER_EQUAL"
    ge.inputs[1].default_value = 999.5
    link(gi.outputs["Value"], ge.inputs[0])
    sw = N("GeometryNodeSwitch")
    sw.input_type = "STRING"
    link(ge.outputs[0], sw.inputs["Switch"])
    link(vp.outputs[0], sw.inputs["False"])
    link(rp.outputs[0], sw.inputs["True"])
    tp = N("FunctionNodeReplaceString")
    tp.inputs["String"].default_value, tp.inputs["Find"].default_value = template, "#"
    link(sw.outputs[0], tp.inputs["Replace"])
    st = N("GeometryNodeStringToCurves")
    st.inputs["Font"].default_value = font
    link(tp.outputs[0], st.inputs["String"])
    link(gi.outputs["Size"], st.inputs["Size"])
    rl, fc, sm = N("GeometryNodeRealizeInstances"), N("GeometryNodeFillCurve"), N("GeometryNodeSetMaterial")
    link(st.outputs[0], rl.inputs[0])
    link(rl.outputs[0], fc.inputs[0])
    link(fc.outputs[0], sm.inputs["Geometry"])
    link(gi.outputs["Material"], sm.inputs["Material"])
    link(sm.outputs[0], go.inputs[0])
    ng["HBC_S92"] = True
    return ng, ids


def screen_empty(coll, cam, name, z):
    """Empty parented to the camera; scale follows the ortho width, so children are fixed in screen space."""
    em = bpy.data.objects.new(name, None)
    coll.objects.link(em)
    em.parent = cam
    em.location = (0.0, 0.0, z)
    for i in (0, 1):
        drv = em.driver_add("scale", i).driver
        drv.type = "AVERAGE"
        var = drv.variables.new()
        var.type = "SINGLE_PROP"
        var.targets[0].id_type = "CAMERA"
        var.targets[0].id = cam.data
        var.targets[0].data_path = "ortho_scale"
    return em


def build_panel(coll, hud, n_final, disc_cols):
    TB = glyphs([LINE1.replace("#", f"{n_final:,}")], FONT_BOLD)
    TR = glyphs([LINE2, LINE3], FONT_REG)
    l1 = LINE1.replace("#", f"{n_final:,}")
    avail = PANEL_MAX_X1 - PANEL_X0 - 2 * PANEL_PAD
    c1 = min(13.0, avail / max(text_w(TB, l1, 1.0), text_w(TR, LINE2, 0.70), text_w(TR, LINE3, 0.62)))
    c1 = math.floor(c1 * 10) / 10
    c2, c3 = round(c1 * 0.70, 2), round(c1 * 0.62, 2)
    tx = PANEL_X0 + PANEL_PAD
    y1 = PANEL_Y0 + PANEL_PAD + c1
    y2 = y1 + 8 + c2
    y3 = y2 + 7 + c3
    y_bot = y3 + PANEL_PAD - 2
    widths = [text_w(TB, l1, c1), text_w(TR, LINE2, c2), text_w(TR, LINE3, c3)]
    x1 = PANEL_X0 + 2 * PANEL_PAD + max(widths)
    mats = OrderedDict((k, material(k, h)) for k, h in HUD_COL.items())
    for i, c in enumerate(disc_cols):
        mats[f"S92_STRIP_{i}"] = material(f"S92_STRIP_{i}", s91.lin_hex(c))
    parts = [("quad", PANEL_X0, PANEL_Y0, x1, y_bot + 3, "S92_PANEL", 0.0)]
    seg = (x1 - PANEL_X0) / len(disc_cols)
    parts += [("quad", PANEL_X0 + i * seg, y_bot, PANEL_X0 + (i + 1) * seg, y_bot + 3, f"S92_STRIP_{i}", 0.001)
              for i in range(len(disc_cols))]
    parts += [("text", TR, LINE2, c2, tx, y2, "S92_TEXT2", 0.002), ("text", TR, LINE3, c3, tx, y3, "S92_TEXT3", 0.002)]
    me = px_mesh("S92_HUD_PANEL", parts, mats, (RES[0] / 2, RES[1] / 2))
    ob = bpy.data.objects.new("S92_HUD_PANEL", me)
    coll.objects.link(ob)
    ob.parent = hud
    f_bold = bpy.data.fonts.load(FONT_BOLD, check_existing=True)
    ng, ids = number_group(f_bold, LINE1)
    tob = bpy.data.objects.new("S92_HUD_COUNTER", bpy.data.meshes.new("S92_HUD_COUNTER"))
    coll.objects.link(tob)
    tob.parent = hud
    tob.location = (nx(tx), ny(y1), 0.003)
    mod = tob.modifiers.new("HBC_S92_Text", "NODES")
    mod.node_group = ng
    s91.set_input(mod, ids["Size"], c1 / TB["H"][5] / RES[0])
    s91.set_input(mod, ids["Material"], mats["S92_TEXT"])
    rect = (PANEL_X0, PANEL_Y0, x1, y_bot + 3)
    return tob, mod, ids, {"rect_px": [round(r, 1) for r in rect], "cap_px": {"line1": c1, "line2": c2, "line3": c3},
                           "text_right_px": [round(tx + w, 1) for w in widths], "lines": [LINE1, LINE2, LINE3]}


# =============================================================================
# 7. DISCIPLINE LABELS FOLLOWING THE DRAWING FRONTS
# =============================================================================
def front_points(E, W, frames):
    """Per frame and discipline: world points where drawing is happening (spine tips, pieces scaling in)."""
    S = {k: [] for k in ("A", "d", "t0", "v", "pmin", "pmax", "dsc", "bc", "bta", "bdsc")}
    for n in MEP:
        w = W[n]
        m = (w["mode"] == 0) & w["main"]
        for k in ("A", "d", "t0", "v", "pmax"):
            S[k].append(w[k][m])
        S["pmin"].append(np.maximum(w["pmin"][m], 0.0))
        S["dsc"].append(np.full(int(m.sum()), DISC_OF[n]))
        b = w["mode"] == 1
        _kk, first = np.unique(w["k"][b], return_index=True)  # one point per scaling element is enough
        idx = np.nonzero(b)[0][first]
        S["bc"].append(w["c"][idx])
        S["bta"].append(w["ta"][idx])
        S["bdsc"].append(np.full(len(idx), DISC_OF[n]))
    A, d, bc = np.vstack(S["A"]), np.vstack(S["d"]), np.vstack(S["bc"])
    t0, v, pmin, pmax, dsc, bta, bdsc = (np.concatenate(S[k]) for k in ("t0", "v", "pmin", "pmax", "dsc", "bta",
                                                                        "bdsc"))
    out = []
    for f in frames:
        tip = (f - t0) * v
        on = (tip >= pmin) & (tip < pmax)
        p = A[on] + d[on] * tip[on, None]
        ob = (bta <= f) & (f < bta + POP)
        out.append((np.vstack([p, bc[ob]]), np.concatenate([dsc[on], bdsc[ob]])))
    return out


def to_px(uv, cam):
    u, v, o = cam
    return np.stack([RES[0] / 2 + (uv[:, 0] - u) / o * RES[0], RES[1] / 2 - (uv[:, 1] - v) / o * RES[0]], axis=1)


def label_tracks(fronts, cs, widths, panel_rect):
    """Smoothed label positions (px, top-left) and alpha per discipline and frame; collisions resolved."""
    nd, nfr = len(DISCIPLINES), len(cs)
    px0, py0, px1, py1 = panel_rect
    pos_w = np.full((nd, nfr, 2), np.nan)
    alpha = np.zeros((nd, nfr))
    active_view = np.zeros((nd, nfr), bool)
    for di in range(nd):
        x, vel, on_run, off_run, vis, a = None, np.zeros(2), 0, 99, False, 0.0
        target = None
        for fi in range(nfr):
            pts, ds = fronts[fi]
            sel = pts[ds == di]
            cand = None
            if len(sel):
                uv = uv_of(sel)
                px = to_px(uv, cs[fi])
                ok = ((px[:, 0] > SAFE[0] + 40) & (px[:, 0] < SAFE[2] - widths[di] - 40) & (px[:, 1] > SAFE[1] + 60)
                      & (px[:, 1] < SAFE[3] - 20)
                      & ~((px[:, 0] < px1 + 30) & (px[:, 1] < py1 + 50)))
                if ok.any():
                    cand = sel[ok]
            if cand is not None:
                active_view[di, fi] = True
                if x is not None and vis:  # keep following the front nearest to the label: no jumps
                    j = int(np.argmin(np.linalg.norm(cand - x, axis=1)))
                else:
                    sub = cand[:: max(1, -(-len(cand) // 200))]
                    dens = (np.linalg.norm(cand[:, None] - sub[None], axis=2) < 4.0).sum(axis=1)
                    j = int(np.argmax(dens))
                target = cand[j]
            on_run, off_run = (on_run + 1, 0) if cand is not None else (0, off_run + 1)
            if not vis and on_run >= 6:
                vis, x, vel = True, target.copy(), np.zeros(2)
            elif vis and off_run >= 30:
                vis = False
            if x is not None and target is not None:
                w0 = 2 * math.pi * 0.55
                dt = 1.0 / FPS
                acc = w0 * w0 * (target - x) - 2 * w0 * vel
                vel = vel + acc * dt
                vmax = LBL_VMAX * cs[fi, 2]  # m/s: at most LBL_VMAX frame widths per second over the drawing
                sp = float(np.linalg.norm(vel))
                if sp > vmax:
                    vel = vel * (vmax / sp)
                x = x + vel * dt
            a = min(1.0, a + 1 / 12) if vis else max(0.0, a - 1 / 12)
            alpha[di, fi] = a
            if x is not None:
                pos_w[di, fi] = x
    # screen rectangles (top-left), clamped into the safe area and below the panel
    rect = np.zeros((nd, nfr, 2))
    for di in range(nd):
        last, fade = None, 0.0
        for fi in range(nfr):
            if np.isnan(pos_w[di, fi, 0]):
                rect[di, fi] = last if last is not None else (SAFE[2] - widths[di], SAFE[3] - LBL_H)
                continue
            p = to_px(uv_of(pos_w[di, fi][None]), cs[fi])[0]
            xr, yr = p[0] + LBL_DX, p[1] - LBL_DY - LBL_H / 2
            x0 = float(np.clip(xr, SAFE[0], SAFE[2] - widths[di]))
            y0 = float(np.clip(yr, SAFE[1], SAFE[3] - LBL_H))
            # a label whose front leaves the frame fades out instead of sticking to the frame edge
            fade = min(1.0, fade + 1 / 12) if abs(x0 - xr) + abs(y0 - yr) > 2.0 else max(0.0, fade - 1 / 12)
            alpha[di, fi] *= 1.0 - fade
            if x0 < px1 + 10 and y0 < py1 + 10:
                y0 = py1 + 10
            rect[di, fi] = last = (x0, y0)
    base = rect.copy()
    for fi in range(nfr):
        on = [di for di in range(nd) if alpha[di, fi] > 0]
        for _it in range(8):
            moved = False
            on.sort(key=lambda di: rect[di, fi, 1])
            for i in range(len(on)):
                for j in range(i + 1, len(on)):
                    a, b = on[i], on[j]
                    ax0, ay0 = rect[a, fi]
                    bx0, by0 = rect[b, fi]
                    if ax0 < bx0 + widths[b] + 6 and bx0 < ax0 + widths[a] + 6 and ay0 < by0 + LBL_H + 4 \
                            and by0 < ay0 + LBL_H + 4:
                        push = ay0 + LBL_H + 4 - by0
                        if by0 + push + LBL_H <= SAFE[3]:
                            rect[b, fi, 1] += push
                        else:
                            rect[a, fi, 1] -= push
                        moved = True
            if not moved:
                break
    off = rect - base
    k = 15
    ker = np.ones(k) / k
    for di in range(nd):
        for c in (0, 1):
            pad = np.pad(off[di, :, c], (k // 2, k // 2), mode="edge")
            off[di, :, c] = np.convolve(pad, ker, mode="valid")
    final = base + off
    overlaps = 0
    for fi in range(nfr):
        on = [di for di in range(nd) if alpha[di, fi] > 0.5]
        for i in range(len(on)):
            for j in range(i + 1, len(on)):
                a, b = on[i], on[j]
                if (final[a, fi, 0] < final[b, fi, 0] + widths[b] and final[b, fi, 0] < final[a, fi, 0] + widths[a]
                        and final[a, fi, 1] < final[b, fi, 1] + LBL_H and final[b, fi, 1] < final[a, fi, 1] + LBL_H):
                    overlaps += 1
    return final, alpha, active_view, overlaps


def build_labels(coll, lab_parent, tracks, alpha, widths, cols):
    TB = glyphs(list(DISCIPLINES), FONT_BOLD)
    white = alpha_material("S92_LBL_TEXT", (1.0, 1.0, 1.0))
    obs = []
    for di, name in enumerate(DISCIPLINES):
        bg = alpha_material(f"S92_LBL_{di}", cols[di])
        mats = OrderedDict([("bg", bg), ("fg", white)])
        parts = [("quad", 0.0, 0.0, widths[di], LBL_H, "bg", 0.0),
                 ("text", TB, name, LBL_CAP, LBL_PAD, LBL_H / 2 + LBL_CAP / 2, "fg", 0.001)]
        ob = bpy.data.objects.new(f"S92_LABEL_{di}", px_mesh(f"S92_LABEL_{di}", parts, mats, (0.0, 0.0)))
        coll.objects.link(ob)
        ob.parent = lab_parent
        ob["alpha"] = 0.0
        last_a = None
        for fi, f in enumerate(range(F_START, F_END + 1)):
            x0, y0 = tracks[di, fi]
            ob.location = (nx(x0), ny(y0), 0.01 * di)
            ob.keyframe_insert("location", frame=f)
            a = round(float(alpha[di, fi]), 4)
            if a != last_a:
                ob["alpha"] = a
                ob.keyframe_insert('["alpha"]', frame=f)
                last_a = a
        for fc in fcurves(ob):
            shape(fc, "LINEAR")
        obs.append(ob)
    return obs


# =============================================================================
# 8. SHEET ADDITIONS (left column of the Stage 09.1 sheet)
# =============================================================================
def sheet_additions(root, J91, today):
    zone = J91["sheet"]["counters_zone_uv"]
    u0, u1 = zone[0] + 0.4, zone[2] - 0.4
    L = s91.Layer("S92_SHEET_ADD")
    slab = bpy.data.objects.get(f"{s91.LEVEL}_SLAB")
    outer = [s91.simplify(o) for o, _h in s91.nest_groups(s91.section_loops(slab, s91.SLAB_CUT_Z))] if slab else []
    notes = ["1. CONCEPTUAL BIM/MEP COORDINATION MODEL -",
             "   NOT FOR CONSTRUCTION, NOT CERTIFIED.",
             "2. ROUTES, SIZES AND IDS FROM THE STAGE 07",
             "   MODEL; LEVEL 03 ONLY.",
             "3. PARTITIONS, DOORS AND CEILINGS ARE NOT",
             "   MODELLED AND NOT SHOWN.",
             "4. SUPPORTS, HANGERS AND ANCHORS NOT SHOWN.",
             "5. DIMENSIONS IN MM, LEVELS IN M.",
             "6. PROJECT NORTH ASSUMED AS MODEL +Y.",
             "7. OPEN ITEMS: SEE STAGE 03.3 - 08 REPORTS."]
    p1_date = str(J91.get("generated", today))[:10]
    revs = [("REV", "DATE", "DESCRIPTION"), ("P1", p1_date, "STAGE 09.1 TECHNICAL DRAWING"),
            ("P2", today, "STAGE 09.2 ANIMATED DRAWING (REV 2)")]
    strings = {"KEY PLAN", "GENERAL NOTES", "REVISIONS", "LEVEL 03  -  FULL FLOOR SHOWN", "P2  -  CONCEPT", "H"}
    strings |= set(notes) | {c for r in revs for c in r}
    T = s91.Metrics(s91.measure(strings))
    info = {"key_plan_loops": len(outer)}
    v = 31.6
    for title in ("KEY PLAN",):
        s91.text(L, T, title, 1.0, u0, v, "INK", 0.0, "L")
        s91.sline(L, (u0, v - 0.9), (u1, v - 0.9), 0.06, s91.DZ_ANNO, "INK", 0.0)
    if outer:
        pts = [s91.w2s(*p) for lp in outer for p in lp]
        us, vs = [p[0] for p in pts], [p[1] for p in pts]
        bw, bh = max(us) - min(us), max(vs) - min(vs)
        box = (u0 + 0.5, 13.0, u1 - 0.5, 29.4)
        k = min((box[2] - box[0]) / bw, (box[3] - box[1]) / bh)
        cu, cv = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        mu, mv = (max(us) + min(us)) / 2, (max(vs) + min(vs)) / 2
        loops = [[(cu + (s91.w2s(*p)[0] - mu) * k, cv + (s91.w2s(*p)[1] - mv) * k) for p in lp] for lp in outer]
        if len(loops) == 2:
            # the slab is cut in two at the core (stair and lift openings): the core zone between the facing
            # tabs of the two wings completes the H outline of the key plan
            lo_, hi_ = sorted(loops, key=lambda q: max(p[1] for p in q))
            ve0, ve1 = max(p[1] for p in lo_), min(p[1] for p in hi_)
            ua = [p[0] for p in lo_ if p[1] > ve0 - 0.05]
            ub = [p[0] for p in hi_ if p[1] < ve1 + 0.05]
            b0, b1 = max(min(ua), min(ub)), min(max(ua), max(ub))
            if ve1 > ve0 and b1 > b0:
                core = s91.rect(b0, ve0, b1, ve1)
                s91.spoly(L, core, s91.DZ_ANNO - 0.001, "KEY_FILL", 0.0)
                s91.sline(L, (b0, ve0), (b0, ve1), 0.09, s91.DZ_ANNO, "INK", 0.0)
                s91.sline(L, (b1, ve0), (b1, ve1), 0.09, s91.DZ_ANNO, "INK", 0.0)
                info["key_plan_core_zone_m"] = [round((b1 - b0) / k, 2), round((ve1 - ve0) / k, 2)]
        for q in loops:
            s91.spoly(L, q, s91.DZ_ANNO - 0.001, "KEY_FILL", 0.0)
            for a, b in zip(q, q[1:] + q[:1], strict=False):
                s91.sline(L, a, b, 0.09, s91.DZ_ANNO, "INK", 0.0)
        info["key_plan_scale"] = round(k, 4)
    s91.text(L, T, "LEVEL 03  -  FULL FLOOR SHOWN", 0.62, u0, 12.0, "INK_GREY", 0.0, "L")
    v = 9.4
    s91.text(L, T, "GENERAL NOTES", 1.0, u0, v, "INK", 0.0, "L")
    s91.sline(L, (u0, v - 0.9), (u1, v - 0.9), 0.06, s91.DZ_ANNO, "INK", 0.0)
    for i, s in enumerate(notes):
        s91.text(L, T, s, 0.62, u0, v - 2.3 - 1.2 * i, "INK", 0.0, "L")
    v = -17.0
    s91.text(L, T, "REVISIONS", 1.0, u0, v, "INK", 0.0, "L")
    s91.sline(L, (u0, v - 0.9), (u1, v - 0.9), 0.06, s91.DZ_ANNO, "INK", 0.0)
    cols = (u0, u0 + 2.6, u0 + 8.6)
    for i, row in enumerate(revs):
        vv = v - 2.4 - 1.7 * i
        for c, s in zip(cols, row, strict=True):
            s91.text(L, T, s, 0.62, c + 0.2, vv, "INK_GREY" if i == 0 else "INK", 0.0, "L")
        s91.sline(L, (u0, vv - 0.85), (u1, vv - 0.85), 0.03, s91.DZ_ANNO, "INK_GREY", 0.0)
    # title block revision cell: P1 -> P2 (white mask over the 09.1 value, new value on top)
    ru0, rv0, ru1, _rv1 = J91["sheet"]["right_panel_uv"]
    tb_top, um = rv0 + 22.5, (ru0 + ru1) / 2
    vv = tb_top - 8.8 - 2.25
    s91.spoly(L, s91.rect(um + 0.4, vv - 0.75, ru1 - 0.3, vv + 0.75), s91.DZ_ANNO + 0.001, "PAPER", 0.0)
    s91.text(L, T, "P2  -  CONCEPT", 0.85, um + 0.7, vv, "INK", 0.0, "L", dz=s91.DZ_ANNO + 0.002)
    me = bpy.data.meshes.new(SHEET_ADD)
    me.from_pydata(L.v, [], L.f)
    me.update()
    me.polygons.foreach_set("material_index", L.m)
    for key in L.keys:
        m = bpy.data.materials.get("DWG_" + key)
        if m is None:
            m = s91.make_material(key, s91.hex_lin("#e9edf1" if key == "KEY_FILL" else "#262626"))
        me.materials.append(m)
    coll = bpy.data.collections.new(SHEET_ADD)
    root.children.link(coll)
    ob = bpy.data.objects.new(SHEET_ADD, me)
    coll.objects.link(ob)
    ob["HBC_DWG_LAYER"] = "S92_SHEET_ADD"
    info.update({"faces": len(L.f), "notes": notes, "revisions": revs, "title_block_revision": "P2 - CONCEPT"})
    return ob, info


# =============================================================================
# 9. COUNTERS AND CHECKS
# =============================================================================
def element_times(E, W):
    st, en = np.full(len(E), np.inf), np.zeros(len(E))
    for n in MEP:
        w = W[n]
        ok = w["k"] >= 0
        np.minimum.at(st, w["k"][ok], w["ta"][ok].astype(np.float32).astype(float))
        np.maximum.at(en, w["k"][ok], w["te"][ok])
    return st, en


def counters(E, st, en):
    lay = np.array([SYSTEM_LAYERS.index(e["layer"]) if e["layer"] in SYSTEM_LAYERS else -1 for e in E])
    ln = np.array([e["len"] for e in E])
    rows = []
    for f in range(F_START, F_END + 1):
        shown = st <= np.float32(f)
        frac = np.clip((f - st) / np.maximum(en - st, 1.0), 0.0, 1.0)
        rows.append({"frame": f, "elements": int(shown.sum()), "length_m": float((ln * frac).sum()),
                     "systems": len({int(x) for x in lay[shown] if x >= 0})})
    return rows


def verify(rows, frames):
    sc, out = bpy.context.scene, []
    for f in frames:
        sc.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        seen = set()
        for n in MEP:
            me = bpy.data.objects["DWG_" + n].evaluated_get(dg).data
            if len(me.polygons):
                a = np.empty(len(me.polygons), dtype=np.int32)
                me.attributes["elem_idx"].data.foreach_get("value", a)
                seen.update(int(x) for x in np.unique(a) if x >= 0)
        row = rows[f - F_START]
        out.append({"frame": f, "elements_evaluated": len(seen), "elements_counter": row["elements"],
                    "ok": len(seen) == row["elements"]})
    sc.frame_set(F_START)
    return out


def activity(fronts, cs):
    """Disciplines with drawing activity inside the frame, per frame (camera composition check)."""
    per = []
    for fi, (pts, ds) in enumerate(fronts):
        if not len(pts):
            per.append(0)
            continue
        px = to_px(uv_of(pts), cs[fi])
        ins = (px[:, 0] >= 0) & (px[:, 0] <= RES[0]) & (px[:, 1] >= 0) & (px[:, 1] <= RES[1])
        per.append(len(set(ds[ins].tolist())))
    return per


# =============================================================================
# 10. BUILD
# =============================================================================
def build(a):
    t0 = time.time()
    src = bpy.data.filepath
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or HERE, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    sc = bpy.context.scene
    if bpy.data.collections.get(s91.ROOT) is None or bpy.data.texts.get(s91.TXT_I) is None:
        raise RuntimeError("Stage 09.1 model expected (drawing collection and drawing index).")
    if bpy.data.collections.get(COLL) or bpy.data.objects.get(CAM):
        raise RuntimeError("Stage 09.2 animation already present; open the Stage 09.1 file.")
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    root = bpy.data.collections[s91.ROOT]
    keep = {o.name for o in root.all_objects}
    before = {"objects": len(bpy.data.objects), "materials": len(bpy.data.materials),
              "model_objects": sum(1 for o in bpy.data.objects if o.name not in keep),
              "layer_faces": {n: len(bpy.data.objects["DWG_" + n].data.polygons) for n in s91.LAYERS}}
    m0 = p5.world_matrix(bpy.data.objects[s91.SRC_CAM])
    s91.CX, s91.CY = m0.translation.x, m0.translation.y
    with open(os.path.join(HERE, s91.REPORT_DIR, s91.TXT_J), encoding="utf-8") as fh:
        J91 = json.load(fh)
    ctl = bpy.data.texts[s91.TXT_C].as_module()
    ctl.mode("DRAWING_2D")
    idx = json.loads(bpy.data.texts[s91.TXT_I].as_string())["elements"]
    E = element_data(idx)
    pm = parent_map()
    full = bpy.data.objects[s91.CAM_FULL]
    full_uv = tuple(float(c) for c in s91.w2s(*p5.world_matrix(full).translation[:2]))
    full_o = full.data.ortho_scale
    frames = np.arange(F_START, F_END + 1)
    cs = camera_series(frames, full_uv, full_o)
    print(f"Stage 09.2 REV2: {len(E)} drawn L03 elements ({time.time() - t0:.1f} s)")

    # ---- drawing geometry and network growth plan --------------------------------------------------------------
    Lms = {n: layer_mesh(bpy.data.objects["DWG_" + n]) for n in MEP}
    G = [None] * len(E)
    for n in MEP:
        Lm = Lms[n]
        order = np.argsort(Lm["ei"], kind="stable")
        ks, first = np.unique(Lm["ei"][order], return_index=True)
        bounds = list(first[1:]) + [len(order)]
        for k, s, t in zip(ks, first, bounds, strict=True):
            if k >= 0:
                G[int(k)] = element_geo(E[int(k)], np.sort(order[s:t]), Lm)
    missing = [e["id"] for e in E if G[e["k"]] is None]
    if missing:
        raise RuntimeError(f"elements without drawing faces: {missing[:5]}")
    adj, roots, kinds = network_graph(E, G, pm)
    print(f"Stage 09.2 REV2: geometry + graph ({time.time() - t0:.1f} s), roots {len(roots)}, edges {kinds}")
    T, P0, state, srcs, W, v, plan = plan_growth(E, G, Lms, adj, roots, cs)
    print(f"Stage 09.2 REV2: growth plan ({time.time() - t0:.1f} s), speeds m/s "
          f"{ {n: round(v[n] * FPS, 1) for n in MEP} }, finish {plan['finish']}")

    # ---- annotations -------------------------------------------------------------------------------------------
    anno = bpy.data.objects["DWG_ANNO_MAIN"]
    La = layer_mesh(anno)
    ta_anno, n_tags = anno_windows(anno, La, W)
    Wa = {"mode": np.ones(len(La["ls"]), int), "A": np.zeros((len(La["ls"]), 2)), "d": np.zeros((len(La["ls"]), 2)),
          "t0": np.zeros(len(La["ls"])), "v": np.zeros(len(La["ls"])), "ta": ta_anno, "c": La["cen"],
          "proj": np.zeros(len(La["P"]))}

    # ---- geometry nodes ------------------------------------------------------------------------------------------
    ng = grow_group()
    mods = {}
    for n in MEP:
        mods[n] = write_growth(bpy.data.objects["DWG_" + n], Lms[n], W[n], ng)
    mods["ANNO_MAIN"] = write_growth(anno, La, Wa, ng)
    contrast = {}
    for key, hexc in CONTRAST.items():
        c = s91.hex_lin(hexc)
        for nm, col in (("DWG_" + key, c), ("DWG_" + key + "_FILL", s91.tint(c, 0.30))):
            m = bpy.data.materials.get(nm)
            if m:
                contrast[nm] = {"before": s91.lin_hex(m.diffuse_color[:3]), "after": s91.lin_hex(col)}
                recolour(m, col)
    print(f"Stage 09.2 REV2: geometry nodes ({time.time() - t0:.1f} s)")

    # ---- camera, overlays ----------------------------------------------------------------------------------------
    coll = bpy.data.collections.new(COLL)
    root.children.link(coll)
    cam = make_camera(coll, full, cs)
    st, en = element_times(E, W)
    rows = counters(E, st, en)
    disc_cols, label_cols, shade_k = [], [], {}
    for name, (_lays, mname) in DISCIPLINES.items():
        c = tuple(bpy.data.materials[mname].diffuse_color[:3])
        disc_cols.append(c)
        lc, k = label_colour(c)
        label_cols.append(lc)
        shade_k[name] = {"drawing": s91.lin_hex(c), "label": s91.lin_hex(lc), "darkened": k,
                         "white_contrast": round(contrast_with_white(lc), 2)}
    hud = screen_empty(coll, cam, HUD, -2.0)
    tob, tmod, tids, panel = build_panel(coll, hud, len(E), disc_cols)
    kf_panel = key_series(tob, tmod, tids["Value"], [(r["frame"], float(r["elements"])) for r in rows])
    TBl = glyphs(list(DISCIPLINES), FONT_BOLD)
    widths = [text_w(TBl, nm, LBL_CAP) + 2 * LBL_PAD for nm in DISCIPLINES]
    fronts = front_points(E, W, frames)
    tracks, alpha, active_view, overlaps = label_tracks(fronts, cs, widths, panel["rect_px"])
    lab = screen_empty(coll, cam, LBL, -2.3)
    build_labels(coll, lab, tracks, alpha, widths, label_cols)
    sheet_ob, sheet_info = sheet_additions(root, J91, time.strftime("%Y-%m-%d"))
    print(f"Stage 09.2 REV2: camera, panel, labels, sheet ({time.time() - t0:.1f} s)")

    # ---- timeline (60 fps master) ----------------------------------------------------------------------------------
    sc.render.fps, sc.render.fps_base = FPS, 1.0
    sc.frame_start, sc.frame_end = F_START, PROJECT_END
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = RES[0], RES[1], 100
    for nm, f in MARKERS:
        sc.timeline_markers.new(nm, frame=f)
    sc.camera = cam
    sc["HBC_S92_ANIMATION"] = f"REV2 frames {F_START}-{F_END} at {FPS} fps"

    # ---- checks ------------------------------------------------------------------------------------------------------
    ver = verify(rows, SAMPLE_FRAMES)
    cchk = camera_checks(cs, J91)
    act = activity(fronts, cs)
    fr = J91["sheet"]["frame_uv"]
    Wd, Hd = fr[2] - fr[0], fr[3] - fr[1]
    pr = panel["rect_px"]
    pu0, pu1 = fr[0] + pr[0] / RES[0] * Wd, fr[0] + pr[2] / RES[0] * Wd
    pv1, pv0 = fr[3] - pr[1] / RES[1] * Hd, fr[3] - pr[3] / RES[1] * Hd
    covered = 0
    for ob in [bpy.data.objects["DWG_" + n] for n in s91.LAYERS] + [sheet_ob]:
        if ob.name == "DWG_SHEET" or ob.hide_render:
            continue
        cen = np.empty(len(ob.data.polygons) * 3, dtype=np.float32)
        ob.data.polygons.foreach_get("center", cen)
        uvp = uv_of(cen.reshape(-1, 3)[:, :2])
        covered += int(((uvp[:, 0] >= pu0) & (uvp[:, 0] <= pu1) & (uvp[:, 1] >= pv0) & (uvp[:, 1] <= pv1)).sum())
    sp_all = np.concatenate([W[n]["mode"] == 0 for n in MEP])
    blob_diag = []
    for g in G:
        if g["blob"]:
            blob_diag.append(float(np.hypot(*np.ptp(g["V"], axis=0))))
    keep2 = {o.name for o in root.all_objects}
    after = {"objects": len(bpy.data.objects), "materials": len(bpy.data.materials),
             "model_objects": sum(1 for o in bpy.data.objects if o.name not in keep2),
             "layer_faces": {n: len(bpy.data.objects["DWG_" + n].data.polygons) for n in s91.LAYERS}}
    tot_len, l03_len = model_lengths()
    S8 = json.loads(bpy.data.texts[s91.TXT_S8].as_string()) if bpy.data.texts.get(s91.TXT_S8) else {}
    s8_net = next((m for m in S8.get("network_lengths", []) if m["key"] == "network_total"), {})
    fin = rows[-1]
    done_frame = next((r["frame"] for r in rows if r["elements"] == len(E)), None)
    act_arr = np.array(act)
    win = slice(30, 450)
    vis = alpha > 0.5
    lab_stats = OrderedDict((nm, {"visible_frames": int(vis[di].sum()),
                                  "active_in_view_frames": int(active_view[di].sum()),
                                  "max_screen_speed_px_per_frame": round(float(np.nanmax(np.hypot(
                                      *np.diff(tracks[di], axis=0).T)[vis[di, 1:]]) if vis[di, 1:].any() else 0.0),
                                      2)})
                            for di, nm in enumerate(DISCIPLINES))
    K = OrderedDict([
        ("counter_recount_on_evaluated_meshes", ver),
        ("counter_recount_ok", all(x["ok"] for x in ver)),
        ("counters_monotonic", all(rows[i]["elements"] >= rows[i - 1]["elements"] for i in range(1, len(rows)))),
        ("all_elements_drawn_by_frame", done_frame),
        ("mep_finish_frame", round(max(plan["finish"].values()), 1)),
        ("annotations_finish_frame", round(float((ta_anno + POP).max()), 1)),
        ("elements_started_from_network_or_source",
         {"source": srcs.count("source"), "network": srcs.count("network"), "seed": srcs.count("seed")}),
        ("growing_spine_faces_share", round(float(sp_all.mean()), 3)),
        ("max_drawing_speed_m_per_frame", round(max(v.values()), 3)),
        ("max_scale_in_element_diag_m", round(max(blob_diag), 2) if blob_diag else 0.0),
        ("disciplines_drawing_in_view_per_frame_1_to_7_5s",
         {"mean": round(float(act_arr[win].mean()), 2), "min": int(act_arr[win].min()),
          "frames_with_at_least_2": int((act_arr[win] >= 2).sum()),
          "frames_with_at_least_3": int((act_arr[win] >= 3).sum()), "frames": win.stop - win.start}),
        ("frames_without_drawing_in_view_1_to_8s", int((act_arr[30:480] == 0).sum())),
        ("camera", cchk),
        ("labels", lab_stats), ("label_overlap_frames", overlaps),
        ("panel_text_fits", max(panel["text_right_px"]) <= panel["rect_px"][2] - PANEL_PAD + 0.5
         and panel["rect_px"][2] <= PANEL_MAX_X1 + 0.5),
        ("drawing_faces_under_panel_at_full_view", covered),
        ("geometry_unchanged", before["layer_faces"] == after["layer_faces"]),
        ("model_objects_unchanged", before["model_objects"] == after["model_objects"])])
    print(f"Stage 09.2 REV2: checks ({time.time() - t0:.1f} s): recount {K['counter_recount_ok']}, done f{done_frame}, "
          f"camera {cchk}, activity {K['disciplines_drawing_in_view_per_frame_1_to_7_5s']}, "
          f"idle {K['frames_without_drawing_in_view_1_to_8s']}, overlaps {overlaps}, under panel {covered}, "
          f"sources {K['elements_started_from_network_or_source']}")

    # ---- report ------------------------------------------------------------------------------------------------------
    keys_s = [0, 60, 120, 180, 240, 300, 360, 420, 480, 540, 599]
    J = OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"),
        ("stage", "09.2 Animated BIM/MEP drawing generation (L03) - revision 2"), ("revision", REVISION),
        ("disclaimer", DISCLAIMER), ("generated", time.strftime("%Y-%m-%d %H:%M:%S")),
        ("input", {"file": os.path.basename(src), "md5": p4.file_md5(src) if src and os.path.isfile(src) else None,
                   "opened_read_only": True}),
        ("output", os.path.basename(out)),
        ("reference", {"file": REFERENCE, "kind": "phone screen recording (592x1280) of an X post; embedded video "
                                                  "about 592x332 px, 32 s; analysed 0:02-0:16 (0:00-0:02 not in the "
                                                  "recording)",
                       "used_for": ["parallel multi-discipline drawing", "continuous close-up camera flight then "
                                    "pull-back to the full sheet", "moving coloured discipline tags",
                                    "compact dark horizontal counter panel", "sheet column with key plan, notes, "
                                    "legend, revisions, title block"],
                       "not_reproduced": ["AI-agent wording", "monitor, room and recording artefacts",
                                          "clash circles and OPEN ISSUES panel (Stage 09.3 scope)",
                                          "rooms, partitions and doors (not in the model)"]}),
        ("timeline", {"fps": FPS, "frames": [F_START, F_END], "seconds": (F_END - F_START + 1) / FPS,
                      "project_frames": [sc.frame_start, sc.frame_end], "project_seconds": PROJECT_END / FPS,
                      "resolution_target": list(RES), "markers": dict(MARKERS), "scene_camera": CAM,
                      "time_of_frame": "t = (frame - 1) / 60 s",
                      "retiming": {"from": "30 fps master, 1200 frames (09.2 rev 1: frames 1-240, 8 s)",
                                   "to": "60 fps master, 2400 frames (09.2 rev 2: frames 1-600, 10 s); Stage 09.3 "
                                         "starts at frame 601",
                                   "rule": "frame_60 = 2 * frame_30 - 1 (same time)",
                                   "note": "the Stage 09.1 file has no keyframed animation; the rev 1 animation is "
                                           "not carried (rev 2 is rebuilt from Stage 09.1), so nothing else needed "
                                           "retiming"}}),
        ("disciplines", OrderedDict((nm, {"layers": lays, "colours": shade_k[nm]})
                                    for nm, (lays, _m) in DISCIPLINES.items())),
        ("method", OrderedDict([
            ("growth", "geometry-nodes group HBC_S92_Grow on every MEP layer and on the annotation layer, after the "
                       "Stage 09.1 reveal modifier (left at 1.0): faces whose start frame g_ta is later than the scene "
                       "frame are deleted; spine faces (pipes, duct runs and their outlines, tray runs) are clipped at "
                       "the moving tip (g_t0, speed g_v, route coordinate g_proj, direction g_dir), keeping their "
                       "width; fittings, terminals, equipment and glyphs scale in from their centre over "
                       f"{POP:.0f} frames (g_vec); everything is evaluated from the scene frame (no keyframes)"),
            ("order", "time-domain multi-source Dijkstra over all MEP layers: parent chains (HVAC, heating, cooling, "
                      "FCU), touching 3D boxes (plumbing, fire, electrical), terminals on the nearest network element "
                      f"within {ATTACH} m, sanitary fixtures on the nearest plumbing element, luminaires on the "
                      "nearest cable tray; a branch starts when the parent's tip passes the junction (route distance "
                      "inside each element from its entry point); sources = tree roots and vertical risers"),
            ("timing", f"window per element: from {ENTER_DELAY} frames after it enters the view until {EXIT_MARGIN} "
                       f"frames before it leaves (at least {MID_SLACK}, at most {MID_MAX} frames after it is well "
                       "inside: box within 60 % of the half-frame); the opening "
                       f"view is drawn from its risers within the first {OPEN_HI} frames; window ends are moved "
                       "upstream along the network and sources start at them, so mains reach junctions in time; an "
                       "element starts at max(window start, neighbour's route reaches the junction); parts the "
                       f"camera does not fly over are drawn {BOOST}x faster around its closest approach; speeds "
                       f"raised if a layer ends after frame {DEADLINE}"),
            ("annotations", f"Stage 09.1 tags (sized for the full sheet) type in during the pull-back, frames {ANNO_FROM}-"
                            f"{ANNO_FROM + ANNO_SPREAD} in the order their networks finished, each over {ANNO_TYPE} "
                            "frames (glyphs left to right) and not before 80 % of "
                            "the drawing within 1.5 m of it is complete"),
            ("camera", "orthographic, rotation of the Stage 09.1 plan; centre = C2 cubic spline through the "
                       "waypoints (zero speed at the ends), zoom = monotone cubic in log space; pull-back centre "
                       "follows the zoom progress with smoothstep; sampled at every native 60 fps frame (Bezier "
                       "keys); last frames equal CAM_S91_DWG_FULL"),
            ("labels", "per discipline the active drawing points inside the frame (spine tips and pieces scaling "
                       "in); the label starts at the densest point, then follows the point nearest to it through a "
                       f"critically damped spring (0.55 Hz, at most {LBL_VMAX} frame widths/s relative to the "
                       "drawing), shows after 6 active frames, hides after 30 idle frames or when its front leaves "
                       "the frame, "
                       "fades over 12 frames; overlaps pushed apart vertically and the offsets smoothed over 15 "
                       "frames; colours = drawing colours darkened to >= 4:1 contrast with white text"),
            ("panel", "screen-fixed (child of the camera, scale driven by ortho width); line 1 is geometry-nodes text "
                      "(Arial Bold) with the keyframed element count; lines 2-3 and the discipline strip are static"),
            ("counters", "ELEMENTS DRAWN = unique L03 element IDs whose first face is visible (start frame <= scene "
                         "frame, same float32 test as the geometry nodes); re-counted on the evaluated meshes")])),
        ("camera_waypoints", {"path_s_uv": [[t, list(p)] for t, p in CAM_PATH], "zoom_s_m": CAM_ZOOM,
                              "pull_end_s": PULL_END, "full_sheet": {"uv": [round(c, 3) for c in full_uv],
                                                                     "ortho": round(full_o, 3)}}),
        ("camera_samples", [{"frame": int(frames[i]), "center_uv": [round(float(cs[i, 0]), 2),
                                                                     round(float(cs[i, 1]), 2)],
                             "ortho": round(float(cs[i, 2]), 2)} for i in keys_s]),
        ("growth", {"layers": OrderedDict((n, {"elements": sum(1 for e in E if e["layer"] == n),
                                               "speed_m_per_s": round(v[n] * FPS, 2),
                                               "start_frame": round(plan["start"][n], 1),
                                               "finish_frame": round(plan["finish"][n], 1),
                                               "faces_growing": int((W[n]["mode"] == 0).sum()),
                                               "faces_scaling_in": int((W[n]["mode"] == 1).sum()),
                                               "faces_without_element": W[n]["orphans"]}) for n in MEP),
                    "graph_edges": kinds, "sources": len(roots), "seeded_parts": plan["seeded_parts"],
                    "elements_flown_over": plan["seen"], "boost_elsewhere": BOOST,
                    "elements_in_opening_view": plan["opening"],
                    "start_minus_window_end_frames": plan["start_minus_window_end_frames"],
                    "elements_started_after_window": plan["started_after_window"], "annotation_tags": n_tags,
                    "finish_by_iteration": plan["finish_by_iteration"]}),
        ("counters", OrderedDict([
            ("panel_line_1", LINE1), ("panel_line_2", LINE2), ("panel_line_3", LINE3),
            ("disciplines", 5), ("systems", len(SYSTEM_LAYERS)),
            ("elements_drawn", {"final": fin["elements"], "display": f"{fin['elements']:,}",
                                "definition": "unique L03 engineering elements of the Stage 09.1 drawing index "
                                              "(one source ID each); supports, hangers, packers, air vents and "
                                              "drains are not drawn and not counted",
                                "l03_engineering_elements_stage8": sum(x.get("L03", 0) for x in
                                                                       S8.get("elements_by_level", {}).values())}),
            ("panel_keyframes", kf_panel),
            ("detailed_statistics", {
                "note": "kept for later presentation (not shown in rev 2): systems started, elements drawn, drawn "
                        "share of the L03 network length (Stage 08 centreline rule)",
                "network_length": {"final_m": round(fin["length_m"], 2), "display": f"{fin['length_m'] / 1000:.2f} km",
                                   "all_l03_m": round(l03_len, 2), "whole_model_same_rule_m": round(tot_len, 2),
                                   "stage8_network_total_model_value_m": s8_net.get("model_value"),
                                   "stage8_method_reproduced": s8_net.get("model_value") is not None
                                   and abs(tot_len - s8_net["model_value"]) < 0.05}}),
            ("per_frame", {"frame": [r["frame"] for r in rows], "elements": [r["elements"] for r in rows],
                           "systems": [r["systems"] for r in rows],
                           "length_km": [round(r["length_m"] / 1000, 3) for r in rows],
                           "disciplines_drawing_in_view": act})])),
        ("panel", panel),
        ("labels", {"names": list(DISCIPLINES), "cap_px": LBL_CAP, "height_px": LBL_H,
                    "widths_px": [round(x, 1) for x in widths], "offset_from_front_px": [LBL_DX, -LBL_DY]}),
        ("sheet_additions", sheet_info),
        ("contrast_changes", contrast),
        ("checks", K),
        ("model_preserved", {"objects_before": before["objects"], "objects_after": after["objects"],
                             "materials_before": before["materials"], "materials_after": after["materials"],
                             "model_objects_outside_drawing": after["model_objects"],
                             "new_objects": sorted(o.name for o in coll.all_objects) + [SHEET_ADD],
                             "saved_mode": "DRAWING_2D", "frame_current": F_START}),
        ("changes_from_rev1", [
            "60 fps master timeline (2400 frames); 09.2 is 10 s (frames 1-600) instead of 8 s at 30 fps",
            "lines grow continuously along their routes instead of whole elements appearing in one frame",
            "all disciplines grow in parallel from their sources instead of one reveal window per system",
            "camera: continuous flight sampled every frame (south wing, core, north wing, pull-back, hold)",
            "compact horizontal panel (5 disciplines, live element count) replaces the vertical panel",
            "moving discipline labels added; sheet key plan, general notes and revision table added"]),
        ("missing_architectural_information", [
            "Partitions, doors, room names and ceilings are not in the model (Stages 01-07) and are not drawn.",
            "Furniture and room layouts are not modelled."]),
        ("known_limitations", [
            "Counters cover level L03 only; whole-building Stage 08 totals are not shown in this sequence.",
            "ELEMENTS DRAWN counts the drawn engineering elements; supports, hangers and some small accessories "
            "of L03 are not drawn (see l03_engineering_elements_stage8).",
            "Growth order follows stored parent chains or touching bounding boxes; it is a presentation order, not "
            "a flow simulation. Luminaires and sanitary fixtures are linked to the nearest tray / pipe for timing "
            "only.",
            "Drawing density is lower than in the reference: L03 has 3,852 drawn elements and no partitions or rooms.",
            "Text of the panel and labels uses the Windows Arial font files (external reference); the overlays are "
            f"children of {CAM} and must be hidden when Stage 09.3 switches to 3D cameras.",
            "Project north assumed as model +Y (Stage 09.1)."]),
        ("open_items_carried", J91.get("open_items_carried"))])
    os.makedirs(rep_dir, exist_ok=True)
    js = json.dumps(J, indent=1, ensure_ascii=False)
    with open(os.path.join(rep_dir, TXT_J), "w", encoding="utf-8") as fh:
        fh.write(js)
    p4.write_text_block(TXT_J, js)
    sc.frame_set(F_START)
    if a["save"]:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out, copy=True, compress=True)
    print(f"Stage 09.2 REV2: saved {out if a['save'] else '(no save)'} ({time.time() - t0:.1f} s); elements "
          f"{fin['elements']}, done at frame {done_frame}")


# =============================================================================
# 11. LOCAL PREVIEW (render of the saved file, nothing saved)
# =============================================================================
def engine_setup(sc, samples):
    sc.render.engine = "BLENDER_EEVEE"
    sc.eevee.taa_render_samples = samples
    sc.render.film_transparent = False
    sc.render.use_motion_blur = False
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"


def ffmpeg(*args):
    ff = shutil.which("ffmpeg")
    if not ff:
        return False
    subprocess.run([ff, "-y", "-loglevel", "error", *args], check=True)
    return True


def render(argv):
    sc = bpy.context.scene
    if sc.camera is None or sc.camera.name != CAM:
        raise RuntimeError("Stage 09.2 file expected (scene camera CAM_S92_DRAWING).")
    out = os.path.abspath(argv[argv.index("--render") + 1])
    samples = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 32
    res = (int(argv[argv.index("--res") + 1]), int(argv[argv.index("--res") + 2])) if "--res" in argv else RES
    os.makedirs(out, exist_ok=True)
    engine_setup(sc, samples)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *res, 100
    log = {"engine": "EEVEE", "samples": samples, "resolution": list(res), "fps": FPS}
    if "--bench" in argv:
        tt = {}
        for f in (1, 300, 600):
            sc.frame_set(f)
            sc.render.filepath = os.path.join(out, f"bench_s{samples}_f{f:03d}.png")
            t = time.time()
            bpy.ops.render.render(write_still=True)
            tt[f] = round(time.time() - t, 2)
        log["bench_s_per_frame"] = tt
        print("Stage 09.2 bench:", json.dumps(log))
        return
    fa, fb = (int(argv[argv.index("--frames") + 1]), int(argv[argv.index("--frames") + 2])) if "--frames" in argv \
        else (F_START, F_END)
    fdir = os.path.join(out, f"frames_{res[0]}x{res[1]}")
    os.makedirs(fdir, exist_ok=True)
    sc.frame_start, sc.frame_end = fa, fb
    sc.render.filepath = os.path.join(fdir, "f_####")
    t = time.time()
    bpy.ops.render.render(animation=True)
    log["frames"] = fb - fa + 1
    log["render_s"] = round(time.time() - t, 1)
    log["s_per_frame"] = round(log["render_s"] / log["frames"], 3)
    if (fa, fb) == (F_START, F_END) and res == RES:
        mp4 = os.path.join(out, MP4)
        t = time.time()
        if ffmpeg("-framerate", str(FPS), "-i", os.path.join(fdir, "f_%04d.png"), "-c:v", "libx264", "-preset", "slow",
                  "-crf", "16", "-pix_fmt", "yuv420p", "-r", str(FPS), "-movflags", "+faststart", mp4):
            log.update({"encode_s": round(time.time() - t, 1), "mp4": MP4, "mp4_bytes": os.path.getsize(mp4)})
        st = {}
        for name, f in STILLS:
            shutil.copyfile(os.path.join(fdir, f"f_{f:04d}.png"), os.path.join(out, name))
            st[name] = {"frame": f, "seconds": round((f - 1) / FPS, 2)}
        log["stills_1920x1080"] = st
        lab = ("drawtext=fontfile='C\\:/Windows/Fonts/arialbd.ttf':text='%{eif\\:floor((n+1)/2)\\:d}.%{eif\\:mod(n+1"
               "\\,2)*5\\:d} s':x=10:y=10:fontsize=20:fontcolor=white:box=1:boxcolor=0x161b21@0.85:boxborderw=5")
        vf = f"select='not(mod(n+1\\,30))',scale=384:216,{lab},tile=5x4:padding=4:margin=4:color=0x8c9399"
        try:
            ffmpeg("-framerate", str(FPS), "-i", os.path.join(fdir, "f_%04d.png"), "-vf", vf, "-frames:v", "1",
                   os.path.join(out, CONTACT))
            log["contact_sheet"] = {"file": CONTACT, "interval_s": 0.5, "tiles": 20, "labelled": True}
        except subprocess.CalledProcessError:
            ffmpeg("-framerate", str(FPS), "-i", os.path.join(fdir, "f_%04d.png"), "-vf",
                   "select='not(mod(n+1\\,30))',scale=384:216,tile=5x4:padding=4:margin=4", "-frames:v", "1",
                   os.path.join(out, CONTACT))
            log["contact_sheet"] = {"file": CONTACT, "interval_s": 0.5, "tiles": 20, "labelled": False}
    rep = os.path.join(HERE, REPORT_DIR, TXT_J)
    if os.path.isfile(rep) and (fa, fb) == (F_START, F_END):
        with open(rep, encoding="utf-8") as fh:
            J = json.load(fh, object_pairs_hook=OrderedDict)
        J["preview"] = {**log, "output_dir": os.path.basename(out)}
        with open(rep, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(J, indent=1, ensure_ascii=False))
    print("Stage 09.2 preview:", json.dumps(log))


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if "--render" in argv:
        render(argv)
    else:
        build(p4.parse_args(sys.argv))


if __name__ == "__main__":
    main()
