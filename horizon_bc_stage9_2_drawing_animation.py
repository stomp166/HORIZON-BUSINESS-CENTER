"""HORIZON BUSINESS CENTER - Stage 09.2 animated BIM/MEP drawing generation (L03, frames 1-240 at 30 fps).

Opens HORIZON_BC_STAGE_09_1.blend read-only and saves HORIZON_BC_STAGE_09_2.blend with the first 8 s of the 40 s
animation (the 1200-frame project timeline is kept):

* the engineering networks of the Stage 09.1 L03 drawing appear progressively along their connected routes
  (network parent chain or touching elements, from risers / mains towards branches and terminals), one keyframed
  reveal window per system, windows overlapping; the per-face reveal_t attribute of the 09.1 layer meshes is
  re-ordered (09.1 values kept as reveal_t_s91), the geometry is not changed;
* a new orthographic camera CAM_S92_DRAWING: close-up start in the dense north-west zone, smooth pan over the
  west wing and core, gradual zoom-out to the full Stage 09.1 sheet at frame 240 (hand-over to Stage 09.3);
* a dark information panel fixed in screen space (upper left) whose counters are keyframed geometry-nodes text
  inputs: MEP systems started, unique L03 engineering elements drawn, L03 network length (Stage 08 per-element
  centreline method), current drawing phase. Counter values are computed from the same reveal data and are
  re-checked on the evaluated meshes.

The 3D model is not changed. Two pale drawing colours (return-air ductwork) get slightly more contrast.

Build:
    blender -b HORIZON_BC_STAGE_09_1.blend --python-exit-code 1 -P horizon_bc_stage9_2_drawing_animation.py -- \
        [--out PATH] [--reports DIR]
Lightweight preview of the saved file (nothing is saved):
    blender -b HORIZON_BC_STAGE_09_2.blend --python-exit-code 1 -P horizon_bc_stage9_2_drawing_animation.py -- \
        --render DIR [--engine WORKBENCH|EEVEE] [--res W H] [--bench] [--stills] [--no-anim]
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

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
s91 = importlib.import_module("horizon_bc_stage9_1_technical_drawing")
p8 = importlib.import_module("horizon_bc_stage8_statistics")
p4, p5 = s91.p4, s91.p5

STAGE = 9.2
FPS, F_START, F_END, PROJECT_END = 30, 1, 240, 1200
RES = (1920, 1080)
COLL, CAM, HUD = "S92_ANIMATION", "CAM_S92_DRAWING", "S92_HUD"
REPORT_DIR = "HBC_Stage9_2_Reports"
TXT_J = "HBC_Stage9_2_Animation.json"
DEFAULT_OUT = os.path.join("..", "HBC_Stage9_2_Deliverables", "HORIZON_BC_STAGE_09_2.blend")
DISCLAIMER = ("AI-assisted conceptual BIM/MEP visualization - NOT for construction and not certified. Animated "
              "presentation of the Stage 09.1 drawing; counters show model quantities of level L03 only.")
FONT_DIR = os.path.join(os.environ.get("WINDIR", "C:/Windows"), "Fonts")
FONT_REG, FONT_BOLD = os.path.join(FONT_DIR, "arial.ttf"), os.path.join(FONT_DIR, "arialbd.ttf")

# reveal windows in frames (30 fps); systems overlap, order follows the brief (1-2 s HVAC ... 6-7 s annotations)
WINDOWS = OrderedDict([("HVAC", (4, 62)), ("HEATING", (50, 100)), ("COOLING", (58, 106)), ("FCU", (84, 112)),
                       ("COLD_WATER", (92, 128)), ("DRAINAGE", (96, 134)), ("HOT_WATER", (100, 132)),
                       ("RECIRCULATION", (106, 138)), ("RAINWATER", (110, 136)), ("SANITARY", (114, 144)),
                       ("FIRE", (122, 172)), ("ELECTRICAL", (150, 188)), ("LIGHTING", (158, 196)),
                       ("ANNO_MAIN", (180, 212))])
MEP = [n for n in WINDOWS if n != "ANNO_MAIN"]
# engineering systems for the MEP SYSTEMS counter (FCU = hydronic terminals, SANITARY = plumbing fixtures)
SYSTEM_LAYERS = ["HVAC", "HEATING", "COOLING", "COLD_WATER", "HOT_WATER", "RECIRCULATION", "DRAINAGE", "RAINWATER",
                 "FIRE", "ELECTRICAL", "LIGHTING"]
PHASES = [("ARCHITECTURE", 1, "S92_SW_GREY"), ("HVAC", WINDOWS["HVAC"][0], "DWG_SA"),
          ("HEATING + COOLING", WINDOWS["HEATING"][0], "DWG_HWF"), ("PLUMBING", WINDOWS["COLD_WATER"][0], "DWG_DCW"),
          ("FIRE PROTECTION", WINDOWS["FIRE"][0], "DWG_SPR"), ("ELECTRICAL", WINDOWS["ELECTRICAL"][0], "DWG_ELP"),
          ("ANNOTATION", WINDOWS["ANNO_MAIN"][0], "S92_SW_WHITE"),
          ("L03 PLAN COMPLETE", WINDOWS["ANNO_MAIN"][1] + 1, "S92_ACCENT")]
TREE_LAYERS = {"HVAC", "HEATING", "COOLING"}  # network parent chain stored on the objects
TERMINALS = {"Sprinkler", "Plumbing Fixture", "Air Terminal", "Lighting Fixture", "Mechanical Equipment",
             "Electrical Equipment", "Terminal Unit", "Pipe Accessory", "Duct Accessory"}
TOUCH, ATTACH, LAM, BIG = 0.05, 2.5, 1.0, 1.0e5  # m
# camera path: (frame, sheet uv centre, ortho width m); the last key is the full Stage 09.1 sheet
CAM_KEYS = [(1, (-2.5, -1.5), 25.0), (62, (-5.0, -13.0), 30.0), (100, (-3.0, -20.5), 36.0), (140, (-1.5, -10.0), 46.0),
            (175, (0.0, 2.0), 58.0)]  # core close-up -> west wing -> core -> east wing -> full sheet
MARKERS = [("S92_START", 1), ("S92_ZOOM_OUT", 175), ("S92_END", F_END)]
SAMPLE_FRAMES = [30, 60, 90, 120, 150, 180, 210, 240]
STILLS = [("HBC_S92_01_1s_f030.png", 30), ("HBC_S92_02_4s_f120.png", 120), ("HBC_S92_03_8s_f240.png", 240)]
# Stage 08 network-length rule (straight-run centrelines): ducts, pipes, FP assemblies, trays / ladders / busbar
EL_LEN_TYPES = ("Cable Tray Run (Perforated 300x100)", "Vertical Cable Ladder 400 (ICT riser)",
                "Vertical Cable Ladder 500 (ELEC riser)", "Rising Busbar Trunking 1600 A",
                "Busbar Trunking Run 1600 A (MSB to ELEC riser)")
CONTRAST = {"RA": "#6fb0ea"}  # return-air ductwork and its tags (09.1: #95cbf3, pale on white); fill follows
HUD_COL = {"S92_PANEL": "#1b2128", "S92_ACCENT": "#3c90e5", "S92_LINE": "#3a4550", "S92_LABEL": "#a3b0bb",
           "S92_TEXT": "#ffffff", "S92_SW_GREY": "#8a949c", "S92_SW_WHITE": "#ffffff"}
# panel layout in pixels of the 1920x1080 frame (x right, y down; text y = baseline); cap heights in px
PANEL = (48, 48, 354, 440)
TX, TX_R = 68, 334
HUD_LABELS = [("LEVEL 03", "B", 24, TX, 92, "S92_TEXT", "L"), ("FFL +8.400", "R", 13, TX_R, 92, "S92_LABEL", "R"),
              ("MEP SYSTEMS", "R", 17, TX, 142, "S92_LABEL", "L"),
              ("ELEMENTS DRAWN", "R", 17, TX, 228, "S92_LABEL", "L"),
              ("NETWORK LENGTH", "R", 17, TX, 314, "S92_LABEL", "L")]
VAL_CAP, KM_CAP, STATUS_CAP = 38, 22, 16
VAL_Y = {"SYSTEMS": 190, "ELEMENTS": 276, "LENGTH": 362}
STATUS_X, STATUS_Y, SWATCH = 94, 420, 16
DIVIDERS = [110, 382]


# =============================================================================
# 1. SMALL HELPERS
# =============================================================================
def nx(px):
    return (px - RES[0] / 2) / RES[0]


def ny(py):
    return (RES[1] / 2 - py) / RES[0]


def material(name, hexc):
    c = s91.hex_lin(hexc)
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = (*c, 1.0)
    nt = m.node_tree
    if nt is None:
        with contextlib.suppress(AttributeError):  # use_nodes is deprecated in Blender 5.x
            m.use_nodes = True
        nt = m.node_tree
    nt.nodes.clear()
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*c, 1.0)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(em.outputs[0], out.inputs["Surface"])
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


# =============================================================================
# 2. ELEMENT DATA (Stage 09.1 index + source objects)
# =============================================================================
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


# =============================================================================
# 3. REVEAL ORDER ALONG CONNECTED ROUTES
# =============================================================================
def layer_order(name, ks, E, focus, pm):
    """Rank the elements of one drawing layer: multi-source Dijkstra over the network graph from the sources
    (tree roots / risers), sources nearer the camera focus starting earlier; terminals hang on their nearest
    network element; unconnected parts start by distance from the focus. Returns elem -> reveal_t, stats."""
    n = len(ks)
    bb = np.array([E[k]["bb"] for k in ks], dtype=float)
    c3 = (bb[:, :3] + bb[:, 3:]) / 2
    adj = [[] for _ in range(n)]
    edges = 0

    def link(a, b):
        nonlocal edges
        w = float(np.linalg.norm(c3[a] - c3[b]))
        adj[a].append((b, w))
        adj[b].append((a, w))
        edges += 1

    roots = []
    if name in TREE_LAYERS:
        pos = {E[k]["id"]: j for j, k in enumerate(ks)}
        for j, k in enumerate(ks):
            p, hops = E[k]["parent"], 0
            while p and p not in pos and hops < 40:
                p, hops = pm.get(p), hops + 1
            if p in pos:
                link(j, pos[p])
            else:
                roots.append(j)
    else:
        lo, hi = bb[:, :3] - TOUCH, bb[:, 3:] + TOUCH
        ov = np.all((lo[:, None, :] <= hi[None, :, :]) & (lo[None, :, :] <= hi[:, None, :]), axis=2)
        for a, b in zip(*np.nonzero(np.triu(ov, 1)), strict=True):
            link(int(a), int(b))
        d = bb[:, 3:] - bb[:, :3]
        roots = [j for j in range(n) if d[j, 2] > s91.RISER_MIN and max(d[j, 0], d[j, 1]) < 0.8]
    net = np.array([j for j in range(n) if adj[j]], dtype=int)
    attached = 0
    if len(net):
        for j in [j for j in range(n) if not adj[j] and E[ks[j]]["cat"] in TERMINALS]:
            dd = np.linalg.norm(c3[net, :2] - c3[j, :2], axis=1)
            m = int(np.argmin(dd))
            if dd[m] <= ATTACH:
                link(j, int(net[m]))
                attached += 1
    df = np.linalg.norm(c3[:, :2] - np.array(focus), axis=1)
    rs = set(roots)
    dist = [LAM * df[j] + (0.0 if j in rs else BIG) for j in range(n)]
    heap = [(dist[j], j) for j in range(n)]
    heapq.heapify(heap)
    done = [False] * n
    while heap:
        d0, a = heapq.heappop(heap)
        if done[a]:
            continue
        done[a] = True
        for b, w in adj[a]:
            if not done[b] and d0 + w < dist[b]:
                dist[b] = d0 + w
                heapq.heappush(heap, (dist[b], b))
    order = sorted(range(n), key=lambda j: (dist[j], df[j]))
    w = 0.3 + np.minimum(np.hypot(bb[:, 3] - bb[:, 0], bb[:, 4] - bb[:, 1]), 6.0)
    tot, cum, r = float(w.sum()), 0.0, {}
    for j in order:
        r[ks[j]] = 0.002 + 0.996 * cum / tot
        cum += float(w[j])
    self_seeded = sum(1 for j in range(n) if dist[j] >= BIG)
    return r, {"elements": n, "sources": len(roots), "graph_edges": edges, "terminals_attached": attached,
               "started_by_focus_distance": self_seeded}


def face_arrays(ob, *names):
    me, nf = ob.data, len(ob.data.polygons)
    out = []
    for nm in names:
        a = me.attributes[nm]
        arr = np.empty(nf, dtype=np.int32 if a.data_type == "INT" else np.float32)
        a.data.foreach_get("value", arr)
        out.append(arr)
    return out


def write_reveal(ob, new):
    me = ob.data
    old, = face_arrays(ob, "reveal_t")
    if "reveal_t_s91" not in me.attributes:
        me.attributes.new("reveal_t_s91", "FLOAT", "FACE").data.foreach_set("value", old)
    me.attributes["reveal_t"].data.foreach_set("value", new.astype(np.float32))
    me.update()
    return old


def anno_order(ob, focus):
    """Annotation tags appear whole (09.1 gave every tag one reveal value), nearest to the camera focus first."""
    old, = face_arrays(ob, "reveal_t")
    cen = np.empty(len(ob.data.polygons) * 3, dtype=np.float32)
    ob.data.polygons.foreach_get("center", cen)
    cen = cen.reshape(-1, 3)
    groups = np.unique(old)
    dist = np.array([np.linalg.norm(cen[old == g, :2].mean(axis=0) - np.array(focus)) for g in groups])
    rank = np.empty(len(groups))
    rank[np.argsort(dist)] = np.arange(len(groups))
    new = np.empty_like(old)
    for g, rk in zip(groups, rank, strict=True):
        new[old == g] = 0.002 + 0.996 * rk / len(groups)
    return new, len(groups)


# =============================================================================
# 4. CAMERA, HUD, COUNTERS
# =============================================================================
def make_camera(coll, full):
    cd = bpy.data.cameras.new(CAM)
    cd.type, cd.clip_start, cd.clip_end, cd.sensor_fit = "ORTHO", 1.0, 150.0, "AUTO"
    cam = bpy.data.objects.new(CAM, cd)
    coll.objects.link(cam)
    mw = p5.world_matrix(full)
    cam.rotation_euler = mw.to_euler()
    z = mw.translation.z
    keys = [(f, s91.s2w(*uv), o) for f, uv, o in CAM_KEYS]
    keys.append((F_END, (mw.translation.x, mw.translation.y), full.data.ortho_scale))
    for f, (x, y), o in keys:
        cam.location = (x, y, z)
        cam.keyframe_insert("location", frame=f)
        cd.ortho_scale = o
        cd.keyframe_insert("ortho_scale", frame=f)
    for fc in fcurves(cam) + fcurves(cd):
        shape(fc, "BEZIER")
    return cam, keys


def cam_state(cam, f):
    fx, fy = fcurve(cam, "location", 0), fcurve(cam, "location", 1)
    return fx.evaluate(f), fy.evaluate(f), fcurve(cam.data, "ortho_scale").evaluate(f)


def camera_checks(cam, J91):
    fr = J91["sheet"]["frame_uv"]
    inside, speed, zoom = True, 0.0, 0.0
    prev = None
    for f in range(F_START, F_END + 1):
        x, y, o = cam_state(cam, f)
        u, v = s91.w2s(x, y)
        hw, hh = o / 2, o * RES[1] / RES[0] / 2
        inside &= (u - hw >= fr[0] - 0.02 and u + hw <= fr[2] + 0.02 and v - hh >= fr[1] - 0.02
                   and v + hh <= fr[3] + 0.02)
        if prev:
            speed = max(speed, math.dist((x, y), prev[:2]) / o * FPS)
            zoom = max(zoom, abs(math.log(o / prev[2])) * FPS)
        prev = (x, y, o)
    return {"view_inside_sheet_all_frames": bool(inside), "max_pan_speed_frame_widths_per_s": round(speed, 3),
            "max_zoom_rate_log_per_s": round(zoom, 3)}


def text_group(name, kind, font, strings=(), swatches=()):
    ng = bpy.data.node_groups.new(name, "GeometryNodeTree")
    io = ng.interface
    io.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    ids = {}
    spec = [("Value", "NodeSocketFloat"), ("Decimals", "NodeSocketInt"), ("Thousands", "NodeSocketBool")] \
        if kind == "number" else [("Index", "NodeSocketInt")]
    for nm, st in [*spec, ("Size", "NodeSocketFloat"), ("Material", "NodeSocketMaterial")]:
        ids[nm] = io.new_socket(nm, in_out="INPUT", socket_type=st).identifier
    N, link = ng.nodes.new, ng.links.new
    gi, go = N("NodeGroupInput"), N("NodeGroupOutput")
    if kind == "number":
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
        link(gi.outputs["Decimals"], vp.inputs["Decimals"])
        ge = N("FunctionNodeCompare")
        ge.data_type, ge.operation = "FLOAT", "GREATER_EQUAL"
        ge.inputs[1].default_value = 999.5
        link(gi.outputs["Value"], ge.inputs[0])
        an = N("FunctionNodeBooleanMath")
        an.operation = "AND"
        link(ge.outputs[0], an.inputs[0])
        link(gi.outputs["Thousands"], an.inputs[1])
        sw = N("GeometryNodeSwitch")
        sw.input_type = "STRING"
        link(an.outputs[0], sw.inputs["Switch"])
        link(vp.outputs[0], sw.inputs["False"])
        link(rp.outputs[0], sw.inputs["True"])
        s_out = sw.outputs[0]
    else:
        ix = N("GeometryNodeIndexSwitch")
        ix.data_type = "STRING"
        while len(ix.index_switch_items) < len(strings):
            ix.index_switch_items.new()
        for k, s in enumerate(strings):
            ix.inputs[1 + k].default_value = s
        link(gi.outputs["Index"], ix.inputs["Index"])
        s_out = ix.outputs[0]
    st = N("GeometryNodeStringToCurves")
    st.inputs["Font"].default_value = font
    link(s_out, st.inputs["String"])
    link(gi.outputs["Size"], st.inputs["Size"])
    rl = N("GeometryNodeRealizeInstances")
    link(st.outputs[0], rl.inputs[0])
    fc = N("GeometryNodeFillCurve")
    link(rl.outputs[0], fc.inputs[0])
    sm = N("GeometryNodeSetMaterial")
    link(fc.outputs[0], sm.inputs["Geometry"])
    link(gi.outputs["Material"], sm.inputs["Material"])
    out = sm.outputs[0]
    if swatches:
        im = N("GeometryNodeIndexSwitch")
        im.data_type = "MATERIAL"
        while len(im.index_switch_items) < len(swatches):
            im.index_switch_items.new()
        for k, m in enumerate(swatches):
            im.inputs[1 + k].default_value = m
        link(gi.outputs["Index"], im.inputs["Index"])
        gr = N("GeometryNodeMeshGrid")
        gr.inputs["Size X"].default_value = gr.inputs["Size Y"].default_value = SWATCH / RES[0]
        gr.inputs["Vertices X"].default_value = gr.inputs["Vertices Y"].default_value = 2
        tr = N("GeometryNodeTransform")
        tr.inputs["Translation"].default_value = ((TX + SWATCH / 2 - STATUS_X) / RES[0], SWATCH / 2 / RES[0], 0.0)
        link(gr.outputs["Mesh"], tr.inputs["Geometry"])
        s2 = N("GeometryNodeSetMaterial")
        link(tr.outputs[0], s2.inputs["Geometry"])
        link(im.outputs[0], s2.inputs["Material"])
        jg = N("GeometryNodeJoinGeometry")
        link(out, jg.inputs[0])
        link(s2.outputs[0], jg.inputs[0])
        out = jg.outputs[0]
    link(out, go.inputs[0])
    ng["HBC_S92"] = True
    return ng, ids


def glyphs(strings, path):
    s91.FONT_FILES[:] = [path]
    try:
        return s91.measure(set(strings) | {"H"})
    finally:
        s91.FONT_FILES[:] = [FONT_REG]


def hud_static(coll, hud, mats, TR, TB):
    V, F, M, names = [], [], [], list(mats)

    def quad(x0, y0, x1, y1, key, z):
        i = len(V)
        V.extend([(nx(x0), ny(y1), z), (nx(x1), ny(y1), z), (nx(x1), ny(y0), z), (nx(x0), ny(y0), z)])
        F.append((i, i + 1, i + 2, i + 3))
        M.append(names.index(key))

    def label(T, s, cap, x, y, key, anchor):
        vs, tr, _x0, x1, _y0, _y1 = T[s]
        k = cap / T["H"][5]
        xs = x - x1 * k if anchor == "R" else x
        i = len(V)
        V.extend((nx(xs + gx * k), ny(y - gy * k), 0.003) for gx, gy in vs)
        for a, b, c in tr:
            F.append((i + a, i + b, i + c))
            M.append(names.index(key))
        return xs + x1 * k

    quad(*PANEL, "S92_PANEL", 0.0)
    quad(PANEL[0], PANEL[1], PANEL[2], PANEL[1] + 4, "S92_ACCENT", 0.002)
    for y in DIVIDERS:
        quad(TX, y, TX_R, y + 1, "S92_LINE", 0.002)
    right = {}
    for s, fnt, cap, x, y, key, anchor in HUD_LABELS:
        right[s] = label(TB if fnt == "B" else TR, s, cap, x, y, key, anchor)
    km_x = TX + TB["0.00"][3] * VAL_CAP / TB["H"][5] + 9
    right["km"] = label(TR, "km", KM_CAP, km_x, VAL_Y["LENGTH"], "S92_LABEL", "L")
    me = bpy.data.meshes.new("S92_HUD_PANEL")
    me.from_pydata(V, [], F)
    for m in mats.values():
        me.materials.append(m)
    me.polygons.foreach_set("material_index", M)
    me.update()
    ob = bpy.data.objects.new("S92_HUD_PANEL", me)
    coll.objects.link(ob)
    ob.parent = hud
    return ob, right


def hud_text(coll, hud, name, group, x, y, inputs):
    ob = bpy.data.objects.new(name, bpy.data.meshes.new(name))
    coll.objects.link(ob)
    ob.parent = hud
    ob.location = (nx(x), ny(y), 0.004)
    mod = ob.modifiers.new("HBC_S92_Text", "NODES")
    mod.node_group = group
    for ident, v in inputs.items():
        s91.set_input(mod, ident, v)
    return ob, mod


def counters(E, rk, prog):
    """Per frame: unique elements revealed (reveal_t <= layer progress, as the geometry nodes do)."""
    lay = np.array([MEP.index(e["layer"]) for e in E])
    r = np.array([rk[e["k"]] for e in E], dtype=np.float32)
    ln = np.array([e["len"] for e in E])
    rows = []
    for f in range(F_START, F_END + 1):
        p = np.array([np.float32(prog[n].evaluate(f)) for n in MEP], dtype=np.float32)
        shown = r <= p[lay]
        sys_on = sum(1 for n in SYSTEM_LAYERS if shown[lay == MEP.index(n)].any())
        phase = max(i for i, (_s, f0, _m) in enumerate(PHASES) if f0 <= f)
        rows.append({"frame": f, "systems": sys_on, "elements": int(shown.sum()), "length_m": float(ln[shown].sum()),
                     "phase": phase})
    return rows


def verify(rows, E, frames):
    """Re-count on the evaluated (geometry-nodes) meshes at sample frames."""
    sc, out = bpy.context.scene, []
    ln = {e["k"]: e["len"] for e in E}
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
                    "length_evaluated_m": round(sum(ln[k] for k in seen), 2),
                    "length_counter_m": round(row["length_m"], 2), "ok": len(seen) == row["elements"]})
    sc.frame_set(F_START)
    return out


def gaps(rows, anno_frames):
    new = [rows[0]["elements"]] + [rows[i]["elements"] - rows[i - 1]["elements"] for i in range(1, len(rows))]
    a, b = WINDOWS["HVAC"][0] + 2, WINDOWS["ANNO_MAIN"][1]
    run = best = 0
    for f in range(a, b + 1):
        idle = new[f - F_START] == 0 and f not in anno_frames
        run = run + 1 if idle else 0
        best = max(best, run)
    return best


# =============================================================================
# 5. BUILD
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
    print(f"Stage 09.2: {len(E)} drawn L03 elements ({time.time() - t0:.1f} s)")

    coll = bpy.data.collections.new(COLL)
    root.children.link(coll)
    cam, cam_keys = make_camera(coll, bpy.data.objects[s91.CAM_FULL])

    # ---- reveal order and progress keyframes --------------------------------------------------------
    rk, stats, faces_half, prog = {}, OrderedDict(), OrderedDict(), {}
    for n, (f0, f1) in WINDOWS.items():
        ob = bpy.data.objects["DWG_" + n]
        x, y, _o = cam_state(cam, f0 if n not in ("LIGHTING", "FCU", "SANITARY") else (f0 + f1) // 2)
        if n == "ANNO_MAIN":
            new, ng = anno_order(ob, (x, y))
            stats[n] = {"tags": ng}
        else:
            ks = [e["k"] for e in E if e["layer"] == n]
            r, stats[n] = layer_order(n, ks, E, (x, y), pm)
            rk.update(r)
            ei, = face_arrays(ob, "elem_idx")
            new = np.array([r.get(int(k), 0.998) for k in ei], dtype=np.float32)
            stats[n]["faces_without_element"] = int((ei < 0).sum())
        old = write_reveal(ob, new)
        faces_half[n] = {"stage9_1": round(float((old <= 0.5).mean()), 3),
                         "stage9_2": round(float((new <= 0.5).mean()), 3)}
        mod = ob.modifiers[ctl.MOD]
        for f, v in ((f0, 0.0), (f1, 1.0)):
            ctl.progress(n, v)
            ob.keyframe_insert(ctl.progress_path(), frame=f)
        prog[n] = fcurve(ob, ctl.progress_path())
        shape(prog[n], "BEZIER")
        mod.show_viewport = mod.show_render = True
    rk_f32 = {k: float(np.float32(v)) for k, v in rk.items()}
    print(f"Stage 09.2: reveal order + keyframes ({time.time() - t0:.1f} s)")

    # ---- contrast of pale drawing colours ------------------------------------------------------------
    contrast = {}
    for key, hexc in CONTRAST.items():
        c = s91.hex_lin(hexc)
        for nm, col in (("DWG_" + key, c), ("DWG_" + key + "_FILL", s91.tint(c, 0.30))):
            m = bpy.data.materials.get(nm)
            if m:
                contrast[nm] = {"before": s91.lin_hex(m.diffuse_color[:3]), "after": s91.lin_hex(col)}
                recolour(m, col)

    # ---- counters ----------------------------------------------------------------------------------------
    rows = counters(E, rk_f32, prog)
    mats = OrderedDict((k, material(k, h)) for k, h in HUD_COL.items())
    hud = bpy.data.objects.new(HUD, None)
    coll.objects.link(hud)
    hud.parent = cam
    hud.location = (0.0, 0.0, -2.0)
    for i in (0, 1):
        drv = hud.driver_add("scale", i).driver
        drv.type = "AVERAGE"
        var = drv.variables.new()
        var.type = "SINGLE_PROP"
        var.targets[0].id_type = "CAMERA"
        var.targets[0].id = cam.data
        var.targets[0].data_path = "ortho_scale"
    TR = glyphs(["MEP SYSTEMS", "ELEMENTS DRAWN", "NETWORK LENGTH", "FFL +8.400", "km"]
                + [p[0] for p in PHASES], FONT_REG)
    el_final = f"{len(E):,}"
    TB = glyphs(["LEVEL 03", "0.00", el_final, "11 / 11"], FONT_BOLD)
    panel, right = hud_static(coll, hud, mats, TR, TB)
    f_bold = bpy.data.fonts.load(FONT_BOLD, check_existing=True)
    f_reg = bpy.data.fonts.load(FONT_REG, check_existing=True)
    g_num, i_num = text_group("HBC_S92_Number", "number", f_bold)
    n_sys = len(SYSTEM_LAYERS)
    g_sys, i_sys = text_group("HBC_S92_Systems", "index", f_bold, [f"{k} / {n_sys}" for k in range(n_sys + 1)])
    sw = [bpy.data.materials.get(p[2]) or mats[p[2]] for p in PHASES]
    g_st, i_st = text_group("HBC_S92_Status", "index", f_reg, [p[0] for p in PHASES], sw)
    vsize, ssize = VAL_CAP / TB["H"][5] / RES[0], STATUS_CAP / TR["H"][5] / RES[0]
    white = mats["S92_TEXT"]
    o_sys, m_sys = hud_text(coll, hud, "S92_HUD_SYSTEMS", g_sys, TX, VAL_Y["SYSTEMS"],
                            {i_sys["Size"]: vsize, i_sys["Material"]: white})
    o_el, m_el = hud_text(coll, hud, "S92_HUD_ELEMENTS", g_num, TX, VAL_Y["ELEMENTS"],
                          {i_num["Size"]: vsize, i_num["Material"]: white, i_num["Decimals"]: 0,
                           i_num["Thousands"]: True})
    o_len, m_len = hud_text(coll, hud, "S92_HUD_LENGTH", g_num, TX, VAL_Y["LENGTH"],
                            {i_num["Size"]: vsize, i_num["Material"]: white, i_num["Decimals"]: 2,
                             i_num["Thousands"]: False})
    o_st, m_st = hud_text(coll, hud, "S92_HUD_STATUS", g_st, STATUS_X, STATUS_Y,
                          {i_st["Size"]: ssize, i_st["Material"]: white})
    kf = {"systems": key_series(o_sys, m_sys, i_sys["Index"], [(r["frame"], r["systems"]) for r in rows]),
          "elements": key_series(o_el, m_el, i_num["Value"], [(r["frame"], float(r["elements"])) for r in rows]),
          "length": key_series(o_len, m_len, i_num["Value"],
                               [(r["frame"], round(r["length_m"] / 1000.0, 2)) for r in rows]),
          "phase": key_series(o_st, m_st, i_st["Index"], [(r["frame"], r["phase"]) for r in rows])}
    sc.frame_set(F_START)
    print(f"Stage 09.2: HUD + counters ({time.time() - t0:.1f} s)")

    # ---- timeline, camera, checks ---------------------------------------------------------------------
    sc.render.fps, sc.render.fps_base = FPS, 1.0
    sc.frame_start, sc.frame_end = F_START, max(sc.frame_end, PROJECT_END)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = RES[0], RES[1], 100
    for nm, f in MARKERS:
        sc.timeline_markers.new(nm, frame=f)
    sc.camera = cam
    sc["HBC_S92_ANIMATION"] = f"frames {F_START}-{F_END}"
    ver = verify(rows, E, SAMPLE_FRAMES)
    cchk = camera_checks(cam, J91)
    fr = J91["sheet"]["frame_uv"]
    W, H = fr[2] - fr[0], fr[3] - fr[1]
    pu0, pu1 = fr[0] + PANEL[0] / RES[0] * W, fr[0] + PANEL[2] / RES[0] * W
    pv1, pv0 = fr[3] - PANEL[1] / RES[1] * H, fr[3] - PANEL[3] / RES[1] * H
    covered = 0
    for n in s91.LAYERS:
        ob = bpy.data.objects["DWG_" + n]
        if n == "SHEET" or ob.hide_render:
            continue
        cen = np.empty(len(ob.data.polygons) * 3, dtype=np.float32)
        ob.data.polygons.foreach_get("center", cen)
        cen = cen.reshape(-1, 3)
        u, v = s91.CY - cen[:, 1], cen[:, 0] - s91.CX
        covered += int(((u >= pu0) & (u <= pu1) & (v >= pv0) & (v <= pv1)).sum())
    widths = {"values_max_right_px": round(max(TX + TB[s][3] * VAL_CAP / TB["H"][5] for s in (el_final, "11 / 11")),
                                           1),
              "km_right_px": round(right["km"], 1),
              "status_max_right_px": round(max(STATUS_X + TR[p[0]][3] * STATUS_CAP / TR["H"][5] for p in PHASES), 1),
              "labels_max_right_px": round(max(right.values()), 1)}
    fits = all(v <= TX_R + 0.5 for v in widths.values())
    (_s0, _f0, c0, *_r0), (_s1, _f1, c1, *_r1) = HUD_LABELS[0], HUD_LABELS[1]
    widths["header_gap_px"] = round((TX_R - TR["FFL +8.400"][3] * c1 / TR["H"][5])
                                    - (TX + TB["LEVEL 03"][3] * c0 / TB["H"][5]), 1)
    fits = fits and widths["header_gap_px"] >= 8
    anno_frames = set(range(*WINDOWS["ANNO_MAIN"]))
    mid = OrderedDict()
    for n in MEP:
        f0, f1 = WINDOWS[n]
        fm = (f0 + f1) // 2
        p = np.float32(prog[n].evaluate(fm))
        ks = [e["k"] for e in E if e["layer"] == n]
        mid[n] = round(sum(1 for k in ks if rk_f32[k] <= p) / max(1, len(ks)), 3)
    keep2 = {o.name for o in root.all_objects}
    after = {"objects": len(bpy.data.objects), "materials": len(bpy.data.materials),
             "model_objects": sum(1 for o in bpy.data.objects if o.name not in keep2),
             "layer_faces": {n: len(bpy.data.objects["DWG_" + n].data.polygons) for n in s91.LAYERS}}
    tot_len, l03_len = model_lengths()
    S8 = json.loads(bpy.data.texts[s91.TXT_S8].as_string()) if bpy.data.texts.get(s91.TXT_S8) else {}
    s8_net = next((m for m in S8.get("network_lengths", []) if m["key"] == "network_total"), {})
    fin = rows[-1]
    drawn_len = sum(e["len"] for e in E)
    K = OrderedDict([
        ("counter_recount_on_evaluated_meshes", ver),
        ("counter_recount_ok", all(v["ok"] for v in ver)),
        ("counters_monotonic", all(rows[i]["elements"] >= rows[i - 1]["elements"]
                                   and rows[i]["length_m"] >= rows[i - 1]["length_m"] - 1e-9
                                   for i in range(1, len(rows)))),
        ("all_elements_drawn_by_frame", next((r["frame"] for r in rows if r["elements"] == len(E)), None)),
        ("elements_revealed_at_window_midpoint", mid),
        ("faces_revealed_at_progress_0_5", faces_half),
        ("longest_idle_run_frames", gaps(rows, anno_frames)),
        ("camera", cchk),
        ("hud_text_right_edges_px", widths), ("hud_text_fits_panel", fits),
        ("drawing_faces_under_panel_at_full_view", covered),
        ("geometry_unchanged", before["layer_faces"] == after["layer_faces"]),
        ("model_objects_unchanged", before["model_objects"] == after["model_objects"])])
    print(f"Stage 09.2: checks ({time.time() - t0:.1f} s): recount ok {K['counter_recount_ok']}, "
          f"camera {cchk}, idle {K['longest_idle_run_frames']}, fits {fits}, under panel {covered}")

    # ---- report ----------------------------------------------------------------------------------------
    cam_rep = [{"frame": f, "center_xy": [round(x, 3), round(y, 3)],
                "center_uv": [round(c, 3) for c in s91.w2s(x, y)], "ortho_scale": round(o, 3)}
               for f, (x, y), o in cam_keys]
    J = OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "09.2 Animated BIM/MEP drawing generation (L03)"),
        ("disclaimer", DISCLAIMER), ("generated", time.strftime("%Y-%m-%d %H:%M:%S")),
        ("input", {"file": os.path.basename(src), "md5": p4.file_md5(src) if src and os.path.isfile(src) else None,
                   "opened_read_only": True}),
        ("output", os.path.basename(out)),
        ("timeline", {"fps": FPS, "frames": [F_START, F_END], "seconds": (F_END - F_START + 1) / FPS,
                      "project_frames": [sc.frame_start, sc.frame_end], "resolution_target": list(RES),
                      "markers": dict(MARKERS), "scene_camera": CAM}),
        ("sequence", OrderedDict((n, {"frames": list(w), "seconds": [round((w[0] - 1) / FPS, 2),
                                                                     round(w[1] / FPS, 2)]})
                                 for n, w in WINDOWS.items())),
        ("static_layers", ["SHEET", "LEGEND", "GRID", "DIMENSIONS", "ARCH"]),
        ("hidden_layers", ["ANNO_DETAIL"]),
        ("phases", [{"status": s, "from_frame": f0, "swatch": m} for s, f0, m in PHASES]),
        ("method", OrderedDict([
            ("reveal", "per-face reveal_t of the Stage 09.1 layer meshes re-ordered (09.1 values kept in "
                       "reveal_t_s91); geometry-nodes input Progress keyframed per layer 0 -> 1 with eased Bezier "
                       "(auto-clamped); faces with reveal_t > Progress are hidden"),
            ("order", "multi-source Dijkstra per layer over the network graph: HVAC / heating / cooling by the "
                      "parent chain stored on the elements, other layers by touching 3D bounding boxes "
                      f"(+{TOUCH} m); sources = tree roots or vertical risers, each starting after a delay equal to "
                      "its distance from the camera centre at the start of the window; terminals (sprinklers, "
                      f"fixtures, valves, diffusers) hang on the nearest network element within {ATTACH} m; "
                      "unconnected parts start by distance from the camera; time share weighted by plan length "
                      "(0.3 m + diagonal, max 6 m) for an even drawing rate"),
            ("annotations", "each Stage 09.1 tag (text, mask, leader, dot) appears whole, nearest to the camera "
                            "first"),
            ("camera", "new orthographic camera, location and ortho scale keyframed (Bezier, auto-clamped), "
                       "rotation of the Stage 09.1 plan; last key equals CAM_S91_DWG_FULL"),
            ("hud", "empty S92_HUD parented to the camera 2 m in front, scale driven by the camera ortho scale "
                    "(AVERAGE driver, no Python), so the panel stays fixed in screen space; static labels are "
                    "Arial glyph triangles, values are geometry-nodes String to Curves (Arial / Arial Bold font "
                    "files of Windows) with keyframed inputs (constant interpolation)"),
            ("counters", "per frame from the same reveal_t and Progress curves the geometry nodes use: an element "
                         "counts when its faces are shown; re-counted on the evaluated meshes at sample frames"),
            ("length_rule", "Stage 08 per-element centreline lengths (HVAC_length_m for ducts, HYD_Path polyline "
                            "for hydronic pipes, BIM_Length_m for plumbing / FP pipes and assemblies and for cable "
                            "trays, vertical ladders and busbar); fittings, equipment and terminals add no length")])),
        ("camera_keys", cam_rep),
        ("reveal_stats", stats),
        ("counters", OrderedDict([
            ("labels", ["MEP SYSTEMS", "ELEMENTS DRAWN", "NETWORK LENGTH", "LEVEL 03"]),
            ("mep_systems", {"layers": SYSTEM_LAYERS, "final": f"{fin['systems']} / {n_sys}",
                             "note": "a system counts once its first element is drawn; FCU and sanitary fixtures "
                                     "are terminals of the hydronic and plumbing systems"}),
            ("elements_drawn", {"final": fin["elements"], "display": f"{fin['elements']:,}",
                                "definition": "unique L03 engineering elements of the Stage 09.1 drawing index "
                                              "(one source ID each); supports, hangers, packers, air vents and "
                                              "drains are not drawn and not counted",
                                "l03_engineering_elements_stage8": sum(v.get("L03", 0) for v in
                                                                       S8.get("elements_by_level", {}).values())}),
            ("network_length", {"final_m": round(fin["length_m"], 2), "display": f"{fin['length_m'] / 1000:.2f} km",
                                "drawn_l03_m": round(drawn_len, 2), "all_l03_m": round(l03_len, 2),
                                "undrawn_l03_m": round(l03_len - drawn_len, 2) + 0.0,
                                "whole_model_same_rule_m": round(tot_len, 2),
                                "stage8_network_total_model_value_m": s8_net.get("model_value"),
                                "stage8_method_reproduced": s8_net.get("model_value") is not None
                                and abs(tot_len - s8_net["model_value"]) < 0.05,
                                "precision": "shown in km with 2 decimals (10 m); Stage 08 found model vs record "
                                             "differences of about 1 m for the whole building"}),
            ("keyframes", kf),
            ("per_frame", {"frame": [r["frame"] for r in rows], "systems": [r["systems"] for r in rows],
                           "elements": [r["elements"] for r in rows],
                           "length_km": [round(r["length_m"] / 1000, 2) for r in rows],
                           "phase": [r["phase"] for r in rows]})])),
        ("hud", {"panel_px_1080p": list(PANEL), "cap_height_px_1080p": {"values": VAL_CAP, "labels": 17,
                                                                         "status": STATUS_CAP, "level": 24},
                 "panel_frame_fraction": [round(PANEL[0] / RES[0], 4), round(PANEL[1] / RES[1], 4),
                                          round(PANEL[2] / RES[0], 4), round(PANEL[3] / RES[1], 4)],
                 "colours": HUD_COL, "objects": [HUD, "S92_HUD_PANEL", "S92_HUD_SYSTEMS", "S92_HUD_ELEMENTS",
                                                 "S92_HUD_LENGTH", "S92_HUD_STATUS"],
                 "fonts": [FONT_REG, FONT_BOLD]}),
        ("contrast_changes", contrast),
        ("checks", K),
        ("model_preserved", {"objects_before": before["objects"], "objects_after": after["objects"],
                             "materials_before": before["materials"], "materials_after": after["materials"],
                             "model_objects_outside_drawing": after["model_objects"],
                             "new_objects": sorted(o.name for o in coll.all_objects),
                             "saved_mode": "DRAWING_2D", "frame_current": F_START}),
        ("stage8_statistics_reused", {"text_block": s91.TXT_S8, "used_for": "network-length rule cross-check and "
                                                                            "L03 element count reference"}),
        ("known_limitations", [
            "Counters cover level L03 only; whole-building Stage 08 totals are not shown in this sequence.",
            "ELEMENTS DRAWN counts the drawn engineering elements; supports, hangers and some small accessories "
            "of L03 are not drawn (see l03_engineering_elements_stage8).",
            "Network length uses model centrelines (Stage 08 rule); fittings add no length.",
            "Reveal order follows stored parent chains (HVAC, hydronic) or touching bounding boxes (other "
            "systems); it is a presentation order, not a hydraulic flow simulation.",
            "Elements appear whole (a long duct run appears in one frame); growth is visible as element-by-element "
            "progression along the routes.",
            "HUD text uses the Windows Arial font files (external reference); the HUD hierarchy is attached to "
            f"{CAM} and must be hidden or kept with that camera when Stage 09.3 switches to 3D cameras.",
            "Project north assumed as model +Y (Stage 09.1)."]),
        ("open_items_carried", J91.get("open_items_carried"))])
    os.makedirs(rep_dir, exist_ok=True)
    js = json.dumps(J, indent=1, ensure_ascii=False)
    with open(os.path.join(rep_dir, TXT_J), "w", encoding="utf-8") as fh:
        fh.write(js)
    p4.write_text_block(TXT_J, js)
    if a["save"]:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out, copy=True, compress=True)
    print(f"Stage 09.2: saved {out if a['save'] else '(no save)'} ({time.time() - t0:.1f} s); elements "
          f"{fin['elements']}, length {fin['length_m']:.2f} m, systems {fin['systems']}/{n_sys}")


# =============================================================================
# 6. LIGHTWEIGHT PREVIEW (render of the saved file, nothing saved)
# =============================================================================
def engine_setup(sc, engine):
    if engine == "WORKBENCH":
        sc.render.engine = "BLENDER_WORKBENCH"
        sh = sc.display.shading
        sh.light, sh.color_type = "FLAT", "MATERIAL"
        sh.show_object_outline = sh.show_cavity = sh.show_shadows = sh.show_specular_highlight = False
        sc.display.render_aa = "16"
    else:
        sc.render.engine = "BLENDER_EEVEE"
        sc.eevee.taa_render_samples = 16
    sc.render.film_transparent = False
    sc.render.use_motion_blur = False
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"


def render(argv):
    sc = bpy.context.scene
    if sc.camera is None or sc.camera.name != CAM:
        raise RuntimeError("Stage 09.2 file expected (scene camera CAM_S92_DRAWING).")
    out = os.path.abspath(argv[argv.index("--render") + 1])
    engine = argv[argv.index("--engine") + 1].upper() if "--engine" in argv else "WORKBENCH"
    res = (int(argv[argv.index("--res") + 1]), int(argv[argv.index("--res") + 2])) if "--res" in argv \
        else (1280, 720)
    os.makedirs(out, exist_ok=True)
    engine_setup(sc, engine)
    log = {"engine": engine, "resolution": list(res), "fps": FPS}
    if "--bench" in argv:
        sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *res, 100
        tt = {}
        for f in (1, 120, 240):
            sc.frame_set(f)
            sc.render.filepath = os.path.join(out, f"bench_{engine.lower()}_f{f:03d}.png")
            t = time.time()
            bpy.ops.render.render(write_still=True)
            tt[f] = round(time.time() - t, 2)
        log["bench_s_per_frame"] = tt
        print("Stage 09.2 bench:", json.dumps(log))
        return
    if "--no-anim" not in argv:
        sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *res, 100
        fdir = os.path.join(out, f"frames_{res[0]}x{res[1]}")
        os.makedirs(fdir, exist_ok=True)
        sc.frame_start, sc.frame_end = F_START, F_END
        sc.render.filepath = os.path.join(fdir, "f_####")
        t = time.time()
        bpy.ops.render.render(animation=True)
        log["frames"] = F_END - F_START + 1
        log["render_s"] = round(time.time() - t, 1)
        log["s_per_frame"] = round(log["render_s"] / log["frames"], 3)
        ff = shutil.which("ffmpeg")
        mp4 = os.path.join(out, f"HBC_S92_preview_{res[0]}x{res[1]}_{FPS}fps.mp4")
        if ff:
            t = time.time()
            subprocess.run([ff, "-y", "-loglevel", "error", "-framerate", str(FPS), "-i",
                            os.path.join(fdir, "f_%04d.png"), "-c:v", "libx264", "-preset", "medium", "-crf", "18",
                            "-pix_fmt", "yuv420p", "-movflags", "+faststart", mp4], check=True)
            log["encode_s"] = round(time.time() - t, 1)
            log["mp4"] = os.path.basename(mp4)
            log["mp4_bytes"] = os.path.getsize(mp4)
    if "--stills" in argv:
        sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *RES, 100
        st = {}
        for name, f in STILLS:
            sc.frame_set(f)
            sc.render.filepath = os.path.join(out, name)
            t = time.time()
            bpy.ops.render.render(write_still=True)
            st[name] = {"frame": f, "seconds": round(f / FPS, 2), "render_s": round(time.time() - t, 2)}
        log["stills_1920x1080"] = st
    rep = os.path.join(HERE, REPORT_DIR, TXT_J)
    if os.path.isfile(rep):
        with open(rep, encoding="utf-8") as fh:
            J = json.load(fh, object_pairs_hook=OrderedDict)
        J["preview"] = {**J.get("preview", {}), **log, "output_dir": os.path.basename(out)}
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
