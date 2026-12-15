"""HORIZON BUSINESS CENTER - Stage 09.6: final presentation (frames 1681-2010, 28.0-33.5 s at 60 fps).

Continues the approved Stage 09.5 shot from frame 1680:
- camera: same direction of travel, speed eased from the inherited 2.5 m/s to a 0.35 m/s drift (C2 at the join),
  rotation rates eased to zero; complete building and the free lower-right area kept in frame;
- polish, only from frame 1681 and ramped over 1.5 s (approved frames unchanged): slab veil alpha 0.22 -> 0.12
  (MEP more saturated and visible) and EEVEE horizon-scan GI distance limited to 3 m (local occlusion, depth);
- statistics panel (reference style: white card, title, label / value rows, separators, green last row, footnote)
  built in an overlay scene and composited over the rendered frames: fade-in and rise from 27.0 s, staggered rows,
  eased counters; values read from the Stage 08 statistics (model-derived) and checked here;
- ending at 33.5 s (reference: panel readable ~5 s before the end; the 40 s / 2400-frame plan is shortened).

Build (in Blender, on HORIZON_BC_STAGE_09_5.blend):
  blender -b HORIZON_BC_STAGE_09_5.blend -P horizon_bc_stage9_6_final.py -- [--out PATH] [--reports DIR] [--no-save]
Render (on HORIZON_BC_STAGE_09_6.blend):
  blender -b HORIZON_BC_STAGE_09_6.blend -P horizon_bc_stage9_6_final.py -- --render DIR [--draft]
  blender -b HORIZON_BC_STAGE_09_6.blend -P horizon_bc_stage9_6_final.py -- --stills DIR F [F ...]

Conceptual visualization only - not for construction; open coordination items remain.
"""

import importlib
import json
import math
import os
import shutil
import sys
import time
from collections import OrderedDict

import bmesh
import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
s95 = importlib.import_module("horizon_bc_stage9_5_reveal")
s94, s93, s92 = s95.s94, s95.s93, s95.s92

FPS, RES = 60, (1920, 1080)
F_KEEP, F0, F_END = 1680, 1681, 2010
CAM = s95.CAM
REPORT_DIR, TXT_J = "HBC_Stage9_6_Reports", "HBC_Stage9_6_Final.json"
STATS_JSON = os.path.join(HERE, "HBC_Stage8_Reports", "HBC_Stage8_Statistics.json")
DEFAULT_OUT = os.path.join("..", "HBC_Stage9_6_Deliverables", "HORIZON_BC_STAGE_09_6.blend")
PREV = os.path.join("..", "HBC_Stage9_5_Deliverables", "previews")

# camera: speed ratio and easing time (s) after 1680; rotation rate eased to zero over the same time
DRIFT_RATIO, EASE_S = 0.14, 3.0
# polish ramps (frames), only after the approved range
RAMP = (F_KEEP, F_KEEP + 90)
VEIL = (0.22, 0.12)
GI_DIST = (40.0, 3.0)          # 40 m ~ the unlimited 0 used up to 1680 (checked by render, report)

# ---------------------------------------------------------------- statistics panel (pixels at 1920 x 1080)
PANEL = {"w": 450, "right": 40, "bottom": 40, "pad": 28, "radius": 18, "title_px": 28, "sub_px": 16,
         "row_h": 48, "label_px": 21, "value_px": 34, "foot_px": 14}
T_PANEL, CARD_FADE, CARD_RISE = 27.0, 0.55, 24.0      # s, s, px
T_TITLE, T_ROW0, ROW_GAP, ROW_FADE, ROW_RISE, COUNT_S = 27.12, 27.35, 0.14, 0.35, 10.0, 1.3
T_FOOT = 28.25
GREEN = "#1e9c53"
FONTS = {"bold": "C:/Windows/Fonts/segoeuib.ttf", "semi": "C:/Windows/Fonts/seguisb.ttf",
         "reg": "C:/Windows/Fonts/segoeui.ttf"}
TITLE, SUBTITLE = "HORIZON BUSINESS CENTER", "Engineering overview  \u00b7  BIM / MEP model"
FOOT = ["Open coordination items remain under review.", "Concept-level visualization \u00b7 not for construction"]


def t_of(f):
    return (np.asarray(f, float) - 1.0) / FPS


def smoother(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * x * (x * (6 * x - 15) + 10)


def ease_out(x):
    x = np.clip(x, 0.0, 1.0)
    return 1.0 - (1.0 - x) ** 3


# =============================================================================
# 1. STATISTICS (Stage 08, model-derived)
# =============================================================================
def stage8_rows():
    with open(STATS_JSON, encoding="utf-8") as fh:
        J = json.load(fh)

    def by_label(lst, label):
        r = [x for x in lst if x.get("label") == label]
        if len(r) != 1:
            raise RuntimeError(f"Stage 08 statistic not found: {label}")
        return r[0]

    floors = int(by_label(J["building"], "Floors (above ground, occupied)")["display_value"])
    systems = [x for x in J["animation"]["element_counters"] if x["label"] != "MEP engineering"]
    total = by_label(J["animation"]["element_counters"], "MEP engineering")["value"]
    if sum(x["value"] for x in systems) != total:
        raise RuntimeError("Stage 08 element counters do not add up")
    net = by_label(J["animation"]["network_counters"], "Combined MEP network")["value"]
    hydro = by_label(J["animation"]["network_counters"], "Heating and chilled water pipework")["value"]
    clashes = int(by_label(J["clash_counters"], "Physical clashes resolved")["display_value"].replace(",", ""))
    # the only recorded length discrepancy (hydronic: record vs model) is 1.1 m; 20.17 km must survive it
    disc_m = 1.11
    lo, hi = round((net - disc_m) / 1000, 2), round((net + disc_m) / 1000, 2)
    if lo != hi:
        raise RuntimeError("network length not stable at 0.01 km")
    rows = [
        {"key": "floors", "label": "Floors", "value": floors, "fmt": "int",
         "source": "Stage 08 building: Floors (above ground, occupied)"},
        {"key": "disciplines", "label": "Engineering disciplines", "value": len(systems), "fmt": "int",
         "source": "Stage 08 element counters: " + ", ".join(x["label"] for x in systems)},
        {"key": "elements", "label": "MEP elements", "value": int(total), "fmt": "int",
         "source": "Stage 08 element counters: MEP engineering (unique active records)"},
        {"key": "network", "label": "MEP network length", "value": round(net / 1000.0, 2), "fmt": "km2",
         "raw_m": net, "hydronic_m": hydro,
         "source": "Stage 08 network counters: Combined MEP network (centreline m); stable at 0.01 km against "
                   "the 1.1 m record/model discrepancy"},
        {"key": "clashes", "label": "Physical clashes resolved", "value": clashes, "fmt": "int", "green": True,
         "source": "Stage 08 clash counters: Physical clashes resolved (documented before/after, unique)"},
    ]
    for r in rows:
        r["display"] = fmt(r, 1.0)
    return rows


def fmt(r, e):
    v = r["value"] * float(e)
    if r["fmt"] == "km2":
        return f"{v:.2f} km"
    return f"{int(round(v)):,}"


# =============================================================================
# 2. CAMERA
# =============================================================================
def camera_path(cam):
    st = s95.state(cam, F_KEEP)
    tau = np.linspace(0.0, (F_END - F_KEEP) / FPS, (F_END - F_KEEP) * 40 + 1)
    g = 1.0 - (1.0 - DRIFT_RATIO) * smoother(tau / EASE_S)             # speed factor, C2 at tau = 0
    gr = 1.0 - smoother(tau / EASE_S)                                   # rotation-rate factor
    S = np.concatenate([[0.0], np.cumsum((g[1:] + g[:-1]) / 2 * np.diff(tau))])
    Sr = np.concatenate([[0.0], np.cumsum((gr[1:] + gr[:-1]) / 2 * np.diff(tau))])
    fr = np.arange(F0, F_END + 1)
    tf = (fr - F_KEEP) / FPS
    s_f, sr_f = np.interp(tf, tau, S), np.interp(tf, tau, Sr)
    loc = st["loc"][None, :] + s_f[:, None] * st["vel"][None, :]
    rot = st["rot"][None, :] + sr_f[:, None] * st["rot_rate"][None, :]
    rot[:, 1] = 0.0
    return {"frames": fr, "loc": loc, "rot": rot, "start": st}


def key_camera(cam, path):
    for fc in s92.fcurves(cam):
        if fc.data_path in ("location", "rotation_euler"):
            for kp in [kp for kp in fc.keyframe_points if kp.co[0] > F_KEEP + 0.5][::-1]:
                fc.keyframe_points.remove(kp)
    for k, f in enumerate(path["frames"]):
        cam.location = tuple(path["loc"][k])
        cam.rotation_euler = tuple(path["rot"][k])
        cam.keyframe_insert("location", frame=int(f))
        cam.keyframe_insert("rotation_euler", frame=int(f))
    for fc in s92.fcurves(cam):
        if fc.data_path in ("location", "rotation_euler"):
            for kp in fc.keyframe_points:
                if kp.co[0] > F_KEEP - 0.5:
                    kp.interpolation = "BEZIER"
                    kp.handle_left_type = kp.handle_right_type = "AUTO_CLAMPED"
            fc.extrapolation = "CONSTANT"
            fc.update()


def motion_report(cam):
    fr = np.arange(1600, F_END + 1)
    loc, rot = s95.series(cam, fr)
    h = 1.0 / FPS
    v = np.diff(loc, axis=0) / h
    a = np.diff(v, axis=0) / h
    j = np.diff(a, axis=0) / h
    sp = np.linalg.norm(v, axis=1)
    rr = np.degrees(np.diff(rot, axis=0)) / h
    i0 = int(np.where(fr == F_KEEP)[0][0])
    m = fr[1:] > F_KEEP
    an = np.linalg.norm(a, axis=1)
    bd = {"speed_m_s": [round(float(x), 4) for x in sp[i0 - 3:i0 + 4]],
          "max_step_change_speed_m_s": round(float(np.abs(np.diff(sp[i0 - 3:i0 + 4])).max()), 5),
          "rate_steps_across_join_deg_s": round(float(np.abs(np.diff(rr[i0 - 1:i0 + 3], axis=0)).max()), 4),
          "rate_steps_before_join_deg_s": round(float(np.abs(np.diff(rr[i0 - 4:i0], axis=0)).max()), 4),
          "accel_steps_across_join_m_s2": round(float(np.abs(np.diff(an[i0 - 1:i0 + 2])).max()), 4),
          "accel_steps_before_join_m_s2": round(float(np.abs(np.diff(an[i0 - 4:i0])).max()), 4)}
    smp = {}
    for f in (1621, 1680, 1681, 1711, 1741, 1771, 1801, 1861, 1921, 1981, F_END):
        k = int(np.where(fr == f)[0][0]) - 1
        smp[str(f)] = {"s": round(float(t_of(f)), 2), "speed_m_s": round(float(sp[k]), 3),
                       "camera": [round(float(c), 2) for c in loc[k + 1]],
                       "yaw_deg": round(math.degrees(rot[k + 1, 2]) + 90.0, 2),
                       "pitch_deg": round(math.degrees(rot[k + 1, 0]) - 90.0, 2)}
    return {"boundary_f1680_f1681": bd, "samples": smp,
            "speed_m_s_range_after_1680": [round(float(sp[m].min()), 3), round(float(sp[m].max()), 3)],
            "speed_monotonic_non_increasing": bool(np.all(np.diff(sp[m]) <= 2e-3)),   # keyed-curve ripple ~1e-3
            "max_accel_m_s2": round(float(an[fr[1:-1] > F_KEEP].max()), 3),
            "max_jerk_m_s3": round(float(np.linalg.norm(j[fr[1:-2] > F_KEEP], axis=1).max()), 3),
            "max_rotation_rate_deg_s": round(float(np.abs(rr[m]).max()), 3),
            "max_roll_deg": round(float(np.degrees(np.abs(rot[:, 1]).max())), 4),
            "lens_mm": cam.data.lens, "clip_m": [cam.data.clip_start, cam.data.clip_end],
            "end_speed_m_s": round(float(sp[-1]), 3)}


# =============================================================================
# 3. PANEL GEOMETRY (pixel frame: x right, y up, origin bottom-left of the 1920 x 1080 image)
# =============================================================================
def panel_layout(rows):
    P = PANEL
    h = (P["pad"] + P["title_px"] + 10 + P["sub_px"] + 18 + len(rows) * P["row_h"] + 10
         + len(FOOT) * (P["foot_px"] + 6) + P["pad"] - 4)
    x1, y0 = RES[0] - P["right"], P["bottom"]
    x0, y1 = x1 - P["w"], y0 + h
    L = {"card": (x0, y0, x1, y1), "h": h}
    y = y1 - P["pad"] - P["title_px"] * 0.5
    L["title_y"] = y
    y -= P["title_px"] * 0.5 + 10 + P["sub_px"] * 0.5
    L["sub_y"] = y
    y -= P["sub_px"] * 0.5 + 18
    L["rows"] = []
    for _r in rows:
        L["rows"].append({"top": y, "mid": y - P["row_h"] / 2, "bottom": y - P["row_h"]})
        y -= P["row_h"]
    y -= 10
    L["foot_y"] = []
    for _f in FOOT:
        y -= P["foot_px"] * 0.5 + 3
        L["foot_y"].append(y)
        y -= P["foot_px"] * 0.5 + 3
    return L


def uv_rect(L, margin_px=0):
    x0, y0, x1, y1 = L["card"]
    return ((x0 - margin_px) / RES[0], (y0 - margin_px) / RES[1], (x1 + margin_px) / RES[0],
            (y1 + margin_px) / RES[1])


def framing(cam, L):
    """Building (dense H boxes) against the panel card at every 2nd frame from the panel start to the end."""
    tx = cam.data.sensor_width / 2.0 / cam.data.lens
    ty = tx * RES[1] / RES[0]
    P = s95.building_points(dense=True)
    fa = int(round(T_PANEL * FPS)) + 1
    fr = np.arange(fa, F_END + 1, 2)
    loc, rot = s95.series(cam, fr)
    r0 = uv_rect(L)
    worst, worst_vis, inside, crop, umin, vmin, umax, vmax = 1e9, 1e9, 0, False, 1.0, 1.0, 0.0, 0.0
    for k in range(len(fr)):
        u, v = s95.project(loc[k], rot[k, 2] + math.pi / 2, rot[k, 0], P, tx, ty)
        inside += int(((u > r0[0]) & (u < r0[2]) & (v > r0[1]) & (v < r0[3])).sum())
        crop |= bool(u.min() < 0 or u.max() > 1 or v.min() < 0 or v.max() > 1)
        dx = np.maximum(np.maximum(r0[0] - u, u - r0[2]), 0.0) * RES[0]
        dy = np.maximum(np.maximum(r0[1] - v, v - r0[3]), 0.0) * RES[1]
        gap = float(np.sqrt(dx * dx + dy * dy).min())
        worst = min(worst, gap)
        if smoother((float(t_of(fr[k])) - T_PANEL) / CARD_FADE) >= 0.05:
            worst_vis = min(worst_vis, gap)
        umin, vmin, umax, vmax = min(umin, u.min()), min(vmin, v.min()), max(umax, u.max()), max(vmax, v.max())
    lu, lv = s95.project(loc[-1], rot[-1, 2] + math.pi / 2, rot[-1, 0], P, tx, ty)
    return {"frames": [int(fr[0]), int(fr[-1])], "panel_uv": [round(x, 4) for x in r0],
            "building_points_inside_panel": inside, "min_gap_building_to_panel_px": round(worst, 1),
            "min_gap_while_card_visible_px": round(worst_vis, 1),
            "cropped": crop, "u_range_all": [round(float(umin), 3), round(float(umax), 3)],
            "v_range_all": [round(float(vmin), 3), round(float(vmax), 3)],
            "final_frame": {"u_range": [round(float(lu.min()), 3), round(float(lu.max()), 3)],
                            "v_range": [round(float(lv.min()), 3), round(float(lv.max()), 3)],
                            "width_fraction": round(float(lu.max() - lu.min()), 3),
                            "centre_u": round(float((lu.max() + lu.min()) / 2), 3)}}


# =============================================================================
# 4. POLISH RAMPS (after 1680 only)
# =============================================================================
def polish():
    ng = bpy.data.node_groups["S95_SLAB_FADE"]
    mrs = [n for n in ng.nodes if n.bl_idname == "ShaderNodeMapRange"
           and abs(n.inputs["To Max"].default_value - VEIL[0]) < 1e-4]
    if len(mrs) != 1:
        raise RuntimeError("veil map range not found")
    sock = mrs[0].inputs["To Max"]
    for val, f in ((VEIL[0], RAMP[0]), (VEIL[1], RAMP[1])):
        sock.default_value = val
        sock.keyframe_insert("default_value", frame=f)
    dp = sock.path_from_id("default_value")
    for fc in s92.fcurves(ng):
        if fc.data_path == dp:
            for kp in fc.keyframe_points:
                kp.interpolation = "BEZIER"
                kp.handle_left_type = kp.handle_right_type = "AUTO_CLAMPED"
            fc.extrapolation = "CONSTANT"
            fc.update()
    gi0 = bpy.context.scene.eevee.fast_gi_distance
    bpy.context.scene["s96_gi_distance_ramp"] = json.dumps({"up_to": RAMP[0], "value_before": gi0,
                                                            "from": GI_DIST[0], "to": GI_DIST[1],
                                                            "frames": [RAMP[0] + 1, RAMP[1]]})
    return {"slab_veil_alpha": {"from": VEIL[0], "to": VEIL[1], "frames": list(RAMP), "curve": "bezier ease"},
            "eevee_gi_distance_m": {"up_to_1680": gi0, "from_1681": GI_DIST[0], "to": GI_DIST[1],
                                    "frames": [RAMP[0] + 1, RAMP[1]], "curve": "smootherstep",
                                    "applied": "per frame by the render loop (the EEVEE property is not "
                                               "animatable); stored in scene['s96_gi_distance_ramp']"},
            "approved_frames": "unchanged (both ramps start after frame 1680)"}


# =============================================================================
# 5. OVERLAY SCENE (statistics panel)
# =============================================================================
def srgb_lin(c):
    c = np.asarray(c, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def hex_lin(h):
    return tuple(srgb_lin([int(h[i:i + 2], 16) / 255.0 for i in (1, 3, 5)]))


def flat_mat(name, rgb):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    em, tr, mx, out, a = (nt.nodes.new(t) for t in ("ShaderNodeEmission", "ShaderNodeBsdfTransparent",
                                                    "ShaderNodeMixShader", "ShaderNodeOutputMaterial",
                                                    "ShaderNodeValue"))
    a.name = a.label = "A"
    a.outputs[0].default_value = 1.0
    em.inputs["Color"].default_value = (*rgb, 1.0)
    em.inputs["Strength"].default_value = 1.0
    nt.links.new(a.outputs[0], mx.inputs["Fac"])
    nt.links.new(tr.outputs[0], mx.inputs[1])
    nt.links.new(em.outputs[0], mx.inputs[2])
    nt.links.new(mx.outputs[0], out.inputs["Surface"])
    m.surface_render_method = "BLENDED"
    m["s96_base_alpha"] = 1.0
    return m


def rounded_rect(name, x0, y0, x1, y1, r, z, mat, coll):
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    pts = []
    for cx, cy, a0 in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
        for k in range(9):
            a = math.radians(a0 + k * 90 / 8)
            pts.append(bm.verts.new((cx + r * math.cos(a), cy + r * math.sin(a), 0.0)))
    bm.faces.new(pts)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    ob.location.z = z
    ob.data.materials.append(mat)
    coll.objects.link(ob)
    return ob


def text_obj(name, body, font, px, x, y, align, rgb, coll, z=2.0):
    cu = bpy.data.curves.new(name, "FONT")
    cu.body, cu.font, cu.size = body, font, px
    cu.align_x, cu.align_y = align, "CENTER"
    ob = bpy.data.objects.new(name, cu)
    ob.location = (x, y, z)
    ob.data.materials.append(flat_mat(name + "_M", rgb))
    coll.objects.link(ob)
    ob["s96_base"] = (x, y)
    return ob


def build_overlay(rows):
    old = bpy.data.scenes.get("S96_STATS_OVERLAY")
    if old is not None:
        raise RuntimeError("overlay scene exists")
    sc = bpy.data.scenes.new("S96_STATS_OVERLAY")
    sc.render.engine = "BLENDER_EEVEE"
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *RES, 100
    sc.render.film_transparent = True
    sc.render.fps = FPS
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGBA"
    sc.view_settings.view_transform = "Standard"
    sc.eevee.taa_render_samples = 16
    sc.frame_start, sc.frame_end = int(round(T_PANEL * FPS)) + 1, F_END
    coll = sc.collection
    cd = bpy.data.cameras.new("CAM_S96_OVERLAY")
    cd.type, cd.ortho_scale, cd.clip_start, cd.clip_end = "ORTHO", float(RES[0]), 0.1, 100.0
    co = bpy.data.objects.new("CAM_S96_OVERLAY", cd)
    co.location = (RES[0] / 2, RES[1] / 2, 50.0)
    coll.objects.link(co)
    sc.camera = co
    fonts = {k: bpy.data.fonts.load(p, check_existing=True) for k, p in FONTS.items()}
    L = panel_layout(rows)
    x0, y0, x1, y1 = L["card"]
    P = PANEL
    card = [rounded_rect("S96_PANEL_CARD", x0, y0, x1, y1, P["radius"], 1.0, flat_mat("S96_CARD_M", (1, 1, 1)),
                         coll)]
    card[0].data.materials[0]["s96_base_alpha"] = 0.95
    for i in range(6):                                     # soft shadow: stacked expanding rounded rects
        g = 2.0 + 3.0 * i
        m = flat_mat(f"S96_SHADOW_{i}_M", (0.0, 0.0, 0.0))
        m["s96_base_alpha"] = 0.022
        card.append(rounded_rect(f"S96_PANEL_SHADOW_{i}", x0 - g, y0 - g - 5, x1 + g, y1 + g - 5,
                                 P["radius"] + g, 0.1 + 0.01 * i, m, coll))
    ink, grey, sub = hex_lin("#11151b"), hex_lin("#363d48"), hex_lin("#6b7380")
    title = text_obj("S96_TITLE", TITLE, fonts["bold"], P["title_px"], x0 + P["pad"], L["title_y"], "LEFT", ink,
                     coll)
    subt = text_obj("S96_SUBTITLE", SUBTITLE, fonts["reg"], P["sub_px"], x0 + P["pad"], L["sub_y"], "LEFT", sub,
                    coll)
    row_objs = []
    for r, g in zip(rows, L["rows"], strict=True):
        lab = text_obj(f"S96_ROW_{r['key']}_LABEL", r["label"], fonts["semi"], P["label_px"], x0 + P["pad"],
                       g["mid"], "LEFT", grey, coll)
        val = text_obj(f"S96_ROW_{r['key']}_VALUE", r["display"], fonts["bold"], P["value_px"], x1 - P["pad"],
                       g["mid"] + 1, "RIGHT", hex_lin(GREEN) if r.get("green") else ink, coll)
        sep = rounded_rect(f"S96_ROW_{r['key']}_SEP", x0 + P["pad"], g["top"] - 0.6, x1 - P["pad"], g["top"] + 0.6,
                           0.3, 1.5, flat_mat(f"S96_ROW_{r['key']}_SEP_M", hex_lin("#20262f")), coll)
        sep.data.materials[0]["s96_base_alpha"] = 0.13
        sep["s96_base"] = (0.0, 0.0)
        row_objs.append((lab, val, sep))
    foot = [text_obj(f"S96_FOOT_{i}", t, fonts["reg"], P["foot_px"], x0 + P["pad"], y, "LEFT", sub, coll)
            for i, (t, y) in enumerate(zip(FOOT, L["foot_y"], strict=True))]
    for o in card:
        o["s96_base"] = (0.0, 0.0)
    sc["s96_rows"] = json.dumps(rows)
    return sc, L, {"card": card, "title": title, "sub": subt, "rows": row_objs, "foot": foot}


def panel_state(f, rows):
    """Alpha / rise / counter progress of every panel element at frame f (deterministic, no keyframes needed)."""
    t = float(t_of(f))
    card = smoother((t - T_PANEL) / CARD_FADE)
    rise = CARD_RISE * (1.0 - ease_out((t - T_PANEL) / (CARD_FADE * 1.6)))
    st = {"card": float(card), "rise": float(rise), "title": float(smoother((t - T_TITLE) / ROW_FADE)),
          "sub": float(smoother((t - T_TITLE - 0.08) / ROW_FADE)), "rows": [],
          "foot": float(smoother((t - T_FOOT) / 0.5))}
    for i, r in enumerate(rows):
        t0 = T_ROW0 + i * ROW_GAP
        a = float(smoother((t - t0) / ROW_FADE))
        e = float(ease_out((t - t0 - 0.05) / COUNT_S))
        st["rows"].append({"alpha": a, "rise": ROW_RISE * (1.0 - float(ease_out((t - t0) / (ROW_FADE * 1.5)))),
                           "progress": e, "text": fmt(r, e)})
    return st


def _set(ob, alpha, dy):
    m = ob.data.materials[0]
    m.node_tree.nodes["A"].outputs[0].default_value = float(m["s96_base_alpha"]) * alpha
    bx, by = ob["s96_base"]
    if ob.type == "FONT":
        ob.location.x, ob.location.y = bx, by + dy
    else:
        ob.location.x, ob.location.y = 0.0, dy


def apply_panel(objs, st):
    for o in objs["card"]:
        _set(o, st["card"], -st["rise"])
    _set(objs["title"], st["card"] * st["title"], -st["rise"])
    _set(objs["sub"], st["card"] * st["sub"], -st["rise"])
    for (lab, val, sep), rs in zip(objs["rows"], st["rows"], strict=True):
        _set(lab, st["card"] * rs["alpha"], -st["rise"] - rs["rise"])
        _set(val, st["card"] * rs["alpha"], -st["rise"] - rs["rise"])
        _set(sep, st["card"] * rs["alpha"], -st["rise"])
        val.data.body = rs["text"]
    for o in objs["foot"]:
        _set(o, st["card"] * st["foot"], -st["rise"])


def overlay_objects(sc):
    ob = {o.name: o for o in sc.collection.objects}
    rows = json.loads(sc["s96_rows"])
    return rows, {"card": [ob["S96_PANEL_CARD"]] + [ob[f"S96_PANEL_SHADOW_{i}"] for i in range(6)],
                  "title": ob["S96_TITLE"], "sub": ob["S96_SUBTITLE"],
                  "rows": [(ob[f"S96_ROW_{r['key']}_LABEL"], ob[f"S96_ROW_{r['key']}_VALUE"],
                            ob[f"S96_ROW_{r['key']}_SEP"]) for r in rows],
                  "foot": [ob[f"S96_FOOT_{i}"] for i in range(len(FOOT))]}


# =============================================================================
# 6. BUILD
# =============================================================================
def build(a):
    t0 = time.time()
    src = bpy.data.filepath
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or HERE, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    cam = bpy.data.objects.get(CAM)
    if cam is None or bpy.data.node_groups.get("S95_SLAB_FADE") is None or \
            bpy.data.scenes.get("S96_STATS_OVERLAY") is not None:
        raise RuntimeError("Open the Stage 09.5 file (Stage 09.6 not yet built).")
    sc = bpy.context.scene
    keys_before = {(fc.data_path, fc.array_index): [tuple(kp.co) for kp in fc.keyframe_points if kp.co[0] <= F_KEEP]
                   for fc in s92.fcurves(cam)}
    rows = stage8_rows()
    path = camera_path(cam)
    key_camera(cam, path)
    keys_after = {(fc.data_path, fc.array_index): [tuple(kp.co) for kp in fc.keyframe_points if kp.co[0] <= F_KEEP]
                  for fc in s92.fcurves(cam)}
    pol = polish()
    sc.frame_end = F_END
    for nm, f in (("S96_FINAL_DRIFT", F0), ("S96_STATS_PANEL", int(round(T_PANEL * FPS)) + 1), ("S96_END", F_END)):
        if sc.timeline_markers.get(nm) is None:
            sc.timeline_markers.new(nm, frame=f)
    ov, L, _objs = build_overlay(rows)
    mot = motion_report(cam)
    frm = framing(cam, L)
    st = {"keys_1_to_1680_unchanged": keys_before == keys_after, "camera_motion": mot, "framing": frm}
    timing = OrderedDict([
        ("panel_start_s", T_PANEL), ("card_fade_s", CARD_FADE), ("card_rise_px", CARD_RISE),
        ("rows_start_s", [round(T_ROW0 + i * ROW_GAP, 2) for i in range(len(rows))]),
        ("counter_duration_s", COUNT_S), ("counter_easing", "ease-out cubic"),
        ("all_final_by_s", round(T_ROW0 + (len(rows) - 1) * ROW_GAP + 0.05 + COUNT_S, 2)),
        ("end_s", round(float(t_of(F_END)), 3))])
    timing["final_numbers_hold_s"] = round(timing["end_s"] - timing["all_final_by_s"], 2)
    J = OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "09.6"),
        ("title", "Final presentation: settle, polish and statistics panel"),
        ("disclaimer", "Conceptual BIM/MEP visualization; not for construction; open coordination items remain."),
        ("source_blend", os.path.basename(src)), ("output_blend", os.path.basename(out)),
        ("timeline", OrderedDict([
            ("fps", FPS), ("previous_plan_frames", 2400), ("final_frames", F_END),
            ("final_duration_s", round(F_END / FPS, 3)), ("stage_frames", [F0, F_END]),
            ("reason", "reference ending: statistics card appears ~26.75 s (recording time) and the video ends "
                       "~5 s later with a near-static camera; stretching to 40 s would add an empty hold")])),
        ("reference", OrderedDict([
            ("file", "original reference (phone screen recording, 592x1280, ~1-1.5 s timing offset)"),
            ("events_recording_s", {"building_settled": 25.5, "card_appears": 26.75, "card_complete": 27.5,
                                    "video_end": 33.0}),
            ("card_style", "white rounded card with soft shadow; bold title, small grey subtitle; label left / "
                           "bold value right; thin separators; last row green; small grey footnote; rows fade in "
                           "top to bottom ~0.15 s apart"),
            ("not_copied", "reference title 'Designed by 6 AI agents' and its figures are not used: the panel "
                           "shows this project's own verified statistics")])),
        ("camera", OrderedDict([
            ("start_state_f1680", {"location": [round(float(x), 3) for x in path["start"]["loc"]],
                                   "velocity_m_s": [round(float(x), 3) for x in path["start"]["vel"]],
                                   "rotation_rate_deg_s": [round(math.degrees(float(x)), 3)
                                                           for x in path["start"]["rot_rate"]]}),
            ("method", f"same direction of travel; speed factor 1 -> {DRIFT_RATIO:.2f} with smootherstep over "
                       f"{EASE_S:.1f} s (zero slope at 1680: speed and acceleration continuous); rotation rate "
                       "eased to zero; lens 35 mm unchanged")])),
        ("polish", pol),
        ("statistics_panel", OrderedDict([
            ("rows", [{k: r[k] for k in ("key", "label", "value", "display", "source")} for r in rows]),
            ("title", TITLE), ("subtitle", SUBTITLE), ("footnote", FOOT), ("timing", timing),
            ("layout_px_1920", {"card": [round(x, 1) for x in L["card"]], **PANEL}),
            ("method", "overlay scene S96_STATS_OVERLAY (orthographic, transparent film) rendered per frame and "
                       "composited over the rendered shot (ffmpeg overlay, straight alpha)"),
            ("fonts", "Segoe UI / Segoe UI Bold (Windows fonts, not packed)")])),
        ("checks", st),
        ("known_limitations", [
            "Panel text at 1920 px: values 34 px, labels 21 px (font size); on a 390 px-wide phone screen in "
            "portrait this is ~7 / ~4 px (as in the reference) - readable in landscape / full screen.",
            "Polish ramps (veil, GI distance) start at 28.0 s; frames up to 1680 keep the approved look.",
            "Ground contact shading remains the Stage 09.5 imitation (the ground receives no real shadows).",
            "The north-face sign is the Stage 09.5 presentation copy of the real south-face sign.",
            "Fonts are external Windows fonts.",
        ]),
        ("open_items_carried", OrderedDict([
            ("stage_03_3", {"trapeze_support_pairs_intersecting": 24, "proposed_openings": 28, "anchor_details": 96}),
            ("stage_04_openings", 18), ("stage_05_openings", 2), ("stage_06_openings", 19),
            ("note", "carried unchanged; model is not for construction; no claim of zero clashes")])),
        ("build_s", round(time.time() - t0, 1)),
    ])
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    os.makedirs(rep_dir, exist_ok=True)
    with open(os.path.join(rep_dir, TXT_J), "w", encoding="utf-8") as fh:
        fh.write(json.dumps(J, indent=1, ensure_ascii=False, default=float))
    print("Stage 09.6: checks", json.dumps(st, default=float))
    if not a["no_save"]:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out, copy=True, compress=True)
        print("Stage 09.6: saved", out)


# =============================================================================
# 7. RENDER / COMPOSITE / QC
# =============================================================================
def gi_distance(f, gi0=0.0):
    if f <= RAMP[0]:
        return gi0
    x = (f - (RAMP[0] + 1)) / (RAMP[1] - RAMP[0] - 1)
    return float(GI_DIST[0] + (GI_DIST[1] - GI_DIST[0]) * smoother(x))


def render_shot(sc, fdir, fa, fb, overwrite):
    """Per-frame render loop (GI distance ramp applied per frame); existing frames are kept (resumable)."""
    gi0 = json.loads(sc["s96_gi_distance_ramp"])["value_before"]
    if fb > RAMP[1]:                     # constant GI distance after the ramp: one resumable animation render
        sc.eevee.fast_gi_distance = GI_DIST[1]
        sc.render.use_overwrite = overwrite
        sc.frame_start, sc.frame_end = max(fa, RAMP[1] + 1), fb
        sc.render.filepath = os.path.join(fdir, "f_####")
        bpy.ops.render.render(animation=True)
        fb = RAMP[1]
    for f in range(fa, fb + 1):
        p = os.path.join(fdir, f"f_{f:04d}.png")
        if os.path.exists(p) and not overwrite:
            continue
        sc.eevee.fast_gi_distance = gi_distance(f, gi0)
        sc.frame_set(f)
        sc.render.filepath = p
        bpy.ops.render.render(write_still=True)
    sc.eevee.fast_gi_distance = gi0


def render_panel(pdir, pct, fa, fb):
    ov = bpy.data.scenes["S96_STATS_OVERLAY"]
    rows, objs = overlay_objects(ov)
    ov.render.resolution_percentage = pct
    os.makedirs(pdir, exist_ok=True)
    for f in range(fa, fb + 1):
        apply_panel(objs, panel_state(f, rows))
        ov.frame_set(f)
        ov.render.filepath = os.path.join(pdir, f"p_{f:04d}.png")
        bpy.ops.render.render(write_still=True, scene=ov.name)


def composite(base_seq, panel_dir, fa, fb, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    s94.ff("-framerate", str(FPS), "-start_number", str(fa), "-i", base_seq, "-framerate", str(FPS),
           "-start_number", str(fa), "-i", os.path.join(panel_dir, "p_%04d.png"), "-filter_complex",
           "[0][1]overlay=format=rgb", "-frames:v", str(fb - fa + 1), "-start_number", str(fa),
           os.path.join(out_dir, "f_%04d.png"))


def link(src, dst):
    if os.path.exists(dst):
        os.remove(dst)
    try:
        os.link(src, dst)
    except OSError:
        shutil.copyfile(src, dst)


def ref_crop(t, out_png):
    ref = REF_VIDEO
    s94.ff("-ss", f"{max(t, 0):.3f}", "-i", ref, "-vf", "crop=592:333:0:418,scale=960:540", "-frames:v", "1",
           out_png)


REF_VIDEO = os.path.join(os.path.expanduser("~"), ".claude", "uploads", "93bdf6b1-8589-4153-b431-74395b097200",
                         "e58737e6-ScreenRecording_12-11-2026_19-26-20_1.mp4")
REF_OFFSET_S = -0.25          # ours -> recording time for the ending (card start 27.0 s vs 26.75 s)
REF_LAST_S = 32.25            # last recording time still showing the video (the phone UI follows)
COMPARE_S = [25.0, 26.0, 27.0, 27.5, 28.0, 29.0, 30.0, 31.5, 33.0]


def render(argv):
    sc = bpy.context.scene
    if bpy.data.scenes.get("S96_STATS_OVERLAY") is None:
        raise RuntimeError("Stage 09.6 file expected.")
    out = os.path.abspath(argv[argv.index("--render") + 1])
    os.makedirs(out, exist_ok=True)
    draft = "--draft" in argv
    pct, samples = (50, 16) if draft else (100, 32)
    s92.engine_setup(sc, samples)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *RES, pct
    tag = "960x540" if draft else "1920x1080"
    prev = os.path.abspath(os.path.join(os.path.dirname(bpy.data.filepath), PREV))
    prev_seq = os.path.join(prev, "draft_960x540" if draft else "frames_all_1920x1080", "f_%04d.png")
    log = {"engine": "EEVEE", "samples": samples, "resolution": [RES[0] * pct // 100, RES[1] * pct // 100],
           "fps": FPS, "draft": draft}
    fdir = os.path.join(out, f"frames_{tag}")
    os.makedirs(fdir, exist_ok=True)
    if not draft:
        sc.frame_set(F_KEEP)                 # 1-1680 reused; 1680 re-rendered from this file as a check
        chk = os.path.join(out, "check_f1680_from_0906.png")
        sc.render.filepath = chk
        bpy.ops.render.render(write_still=True)
        log["f1680_psnr_vs_0905"] = s94.psnr(chk, prev_seq % F_KEEP, out)
    t = time.time()
    render_shot(sc, fdir, F0, F_END, "--overwrite" in argv)
    log.update({"frames": [F0, F_END], "render_s": round(time.time() - t, 1)})
    log["s_per_frame"] = round(log["render_s"] / (F_END - F0 + 1), 3)
    fa = int(round(T_PANEL * FPS)) + 1
    pdir = os.path.join(out, f"panel_{tag}")
    t = time.time()
    render_panel(pdir, pct, fa, F_END)
    log["panel_render_s"] = round(time.time() - t, 1)
    bdir = os.path.join(out, f"base_{tag}")             # shot without panel: 09.5 frames + new frames
    adir = os.path.join(out, f"frames_all_{tag}")
    os.makedirs(bdir, exist_ok=True)
    os.makedirs(adir, exist_ok=True)
    first = 1 if not draft else 1201
    for f in range(first, F_END + 1):
        src = prev_seq % f if f <= F_KEEP else os.path.join(fdir, f"f_{f:04d}.png")
        link(src, os.path.join(bdir, f"f_{f:04d}.png"))
    cdir = os.path.join(out, f"comp_{tag}")
    composite(os.path.join(bdir, "f_%04d.png"), pdir, fa, F_END, cdir)
    for f in range(first, F_END + 1):
        src = os.path.join(bdir if f < fa else cdir, f"f_{f:04d}.png")
        link(src, os.path.join(adir, f"f_{f:04d}.png"))
    seq = os.path.join(adir, "f_%04d.png")
    t = time.time()
    if draft:
        mp4 = os.path.join(out, f"HBC_S96_draft_f{first}-{F_END}_960x540.mp4")
        s94.ff("-framerate", str(FPS), "-start_number", str(first), "-i", seq, "-c:v", "libx264", "-crf", "18",
               "-pix_fmt", "yuv420p", mp4)
        log["draft_mp4"] = [os.path.basename(mp4), *s94.probe_frames(mp4)]
    else:
        full = os.path.join(out, "HBC_S96_preview_1920x1080_60fps.mp4")
        seg = os.path.join(out, "HBC_S96_final_26-33.5s_1920x1080_60fps.mp4")
        s94.ff("-framerate", str(FPS), "-i", seq, "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt",
               "yuv420p", "-r", str(FPS), "-movflags", "+faststart", full)
        s94.ff("-framerate", str(FPS), "-start_number", "1561", "-i", seq, "-frames:v", str(F_END - 1561 + 1),
               "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p", "-movflags",
               "+faststart", seg)
        log.update({"mp4": os.path.basename(full), "mp4_frames_duration": s94.probe_frames(full),
                    "segment_mp4": os.path.basename(seg), "segment_frames_duration": s94.probe_frames(seg)})
        log["frame_difference"] = s93.frame_diff(full, os.path.join(out, "frame_diff_yavg.txt"))
        log["join_clip"] = s94.quarter(seq, 1620, 1740, out, "HBC_S96_join_f1620-1740")
    log["encode_s"] = round(time.time() - t, 1)
    # contact sheet 26.00 .. 33.25 s every 0.25 s + last frame (31 + 1 tiles), labelled
    cs = [min(int(round(s * FPS)) + 1, F_END) for s in np.arange(26.0, 33.5, 0.25)] + [F_END]
    tiles = []
    tdir = os.path.join(out, "_tiles")
    os.makedirs(tdir, exist_ok=True)
    for i, f in enumerate(cs):
        tp = os.path.join(tdir, f"t_{i:02d}.png")
        lab = f"{(f - 1) / FPS:.2f} s".replace(":", "\\:")
        s94.ff("-i", seq % f, "-vf", f"scale=384:216,drawtext=fontfile='C\\:/Windows/Fonts/arialbd.ttf':text='{lab}'"
               ":x=6:y=6:fontsize=16:fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=4", tp)
        tiles.append(tp)
    sheet = os.path.join(out, f"HBC_S96_contact_sheet_26-33.5s{'_draft' if draft else ''}.png")
    s94.ff("-framerate", "1", "-i", os.path.join(tdir, "t_%02d.png"), "-vf", "tile=8x4:padding=4:color=0x303030",
           "-frames:v", "1", sheet)
    shutil.rmtree(tdir, ignore_errors=True)
    log["contact_sheet"] = {"file": os.path.basename(sheet), "interval_s": 0.25, "tiles": len(cs)}
    # side-by-side with the reference ending
    cdir2 = os.path.join(out, "reference_comparison")
    os.makedirs(cdir2, exist_ok=True)
    pairs = []
    for s in COMPARE_S:
        f = min(int(round(s * FPS)) + 1, F_END)
        rp, op = os.path.join(cdir2, "_r.png"), os.path.join(cdir2, f"HBC_S96_vs_reference_{s:05.2f}s.png")
        ref_crop(min(s + REF_OFFSET_S, REF_LAST_S), rp)
        s94.ff("-i", seq % f, "-i", rp, "-filter_complex", "[0]scale=960:540[a];[a][1]hstack", op)
        pairs.append({"ours_s": s, "ours_frame": f, "reference_recording_s": round(min(s + REF_OFFSET_S, REF_LAST_S), 2),
                      "file": os.path.basename(op)})
        os.remove(rp)
    log["reference_comparison"] = pairs
    if not draft:
        stl = {}
        for s in (27.0, 27.5, 28.0, 29.0, 30.0, 33.5):
            f = min(int(round(s * FPS)) + 1, F_END)
            nm = f"HBC_S96_still_{s:05.2f}s_f{f:04d}.png"
            shutil.copyfile(seq % f, os.path.join(out, nm))
            stl[nm] = {"frame": f}
        log["stills"] = stl
    rep = os.path.join(HERE, REPORT_DIR, TXT_J)
    if os.path.isfile(rep) and not draft:
        with open(rep, encoding="utf-8") as fh:
            J = json.load(fh, object_pairs_hook=OrderedDict)
        J["preview"] = {**log, "output_dir": os.path.basename(out)}
        with open(rep, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(J, indent=1, ensure_ascii=False))
    print("Stage 09.6 render:", json.dumps(log))


def hires_still(argv):
    """Final high-resolution still (3840 x 2160, native render) with and without the panel."""
    sc = bpy.context.scene
    out = os.path.abspath(argv[argv.index("--hires") + 1])
    os.makedirs(out, exist_ok=True)
    s92.engine_setup(sc, 64)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = 3840, 2160, 100
    sc.eevee.fast_gi_distance = gi_distance(F_END)
    sc.frame_set(F_END)
    base = os.path.join(out, "HBC_S96_final_3840x2160_no_panel.png")
    sc.render.filepath = base
    bpy.ops.render.render(write_still=True)
    ov = bpy.data.scenes["S96_STATS_OVERLAY"]
    rows, objs = overlay_objects(ov)
    ov.render.resolution_x, ov.render.resolution_y, ov.render.resolution_percentage = 3840, 2160, 100
    ov.camera.data.ortho_scale = float(RES[0])                      # same layout, rendered at twice the pixels
    apply_panel(objs, panel_state(F_END, rows))
    ov.frame_set(F_END)
    pp = os.path.join(out, "_panel_4k.png")
    ov.render.filepath = pp
    bpy.ops.render.render(write_still=True, scene=ov.name)
    s94.ff("-i", base, "-i", pp, "-filter_complex", "[0][1]overlay=format=rgb",
           os.path.join(out, "HBC_S96_final_3840x2160.png"))
    os.remove(pp)
    print("Stage 09.6 hires: done")


def stills(argv):
    sc = bpy.context.scene
    out = os.path.abspath(argv[argv.index("--stills") + 1])
    os.makedirs(out, exist_ok=True)
    sc.render.resolution_percentage, sc.eevee.taa_render_samples = 50, 16
    gi0 = json.loads(sc["s96_gi_distance_ramp"])["value_before"]
    for f in argv[argv.index("--stills") + 2:]:
        if not f.isdigit():
            break
        sc.eevee.fast_gi_distance = gi_distance(int(f), gi0)
        sc.frame_set(int(f))
        sc.render.filepath = os.path.join(out, f"probe_f{int(f):04d}.png")
        bpy.ops.render.render(write_still=True)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if "--render" in argv:
        render(argv)
    elif "--hires" in argv:
        hires_still(argv)
    elif "--stills" in argv:
        stills(argv)
    else:
        build({"out": argv[argv.index("--out") + 1] if "--out" in argv else None,
               "reports": argv[argv.index("--reports") + 1] if "--reports" in argv else None,
               "no_save": "--no-save" in argv})


if __name__ == "__main__":
    main()
