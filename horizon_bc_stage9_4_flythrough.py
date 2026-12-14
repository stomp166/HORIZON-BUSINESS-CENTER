"""HORIZON BUSINESS CENTER - Stage 09.4: cinematic interior MEP flythrough (frames 1021-1320, 17-22 s at 60 fps).

Opens the approved HORIZON_BC_STAGE_09_3_REV2.blend read-only and continues the same camera (CAM_S93_3D) from its
evaluated state at frame 1020: no camera switch, no stop.

* 1021-1080 (17-18 s): forward flight east beside the supply-air main of the west wing.
* 1080-1140 (18-19 s): controlled left turn under the main into the bay between column lines 2 and 3.
* 1140-1275 (19-21.25 s): north along the supply-air branch duct, columns E-3 / F-3 passing on the right.
* 1260-1320 (21-22 s): right turn out through the west-wing inner face between columns F-3 and G-3 into the north
  courtyard, ending toward the east wing across it; the camera starts to rise and tilt up (Stage 09.5 continues).

The other floors (L01-L02, L04-L06, roof) are brought in progressively by one reveal front (material clip in a
shared node group: horizontal distance from the north courtyard plus 1.5 x vertical distance from L03), so the
building assembles around the flight without popping. They cast no sun shadows, so the approved L03 lighting does
not change. L03 hanger rods and rainwater stacks, cut at 11.78 / 12.40 in 09.3, are restored by the same front
together with the L04 slab. Geometry, IDs and the hidden multi-storey bracket object are unchanged.

Build:
    blender -b HORIZON_BC_STAGE_09_3_REV2.blend --python-exit-code 1 -P horizon_bc_stage9_4_flythrough.py -- \
        [--out PATH] [--reports DIR] [--no-save]
Local preview of the saved file (nothing is saved):
    blender -b HORIZON_BC_STAGE_09_4.blend --python-exit-code 1 -P horizon_bc_stage9_4_flythrough.py -- \
        --render DIR [--samples N] [--bench] [--draft] [--frames A B] [--prev-frames DIR]
"""

import contextlib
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
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
s93 = importlib.import_module("horizon_bc_stage9_3_coordination")
s92, s91, p4 = s93.s92, s93.s91, s93.p4

# =============================================================================
# 0. CONSTANTS
# =============================================================================
STAGE = "9.4"
FPS, RES, PROJECT_END = s93.FPS, s93.RES, s93.PROJECT_END
F_PREV, F0, F1 = 1020, 1021, 1320
CAM = s93.CAM3D
REPORT_DIR, TXT_J = "HBC_Stage9_4_Reports", "HBC_Stage9_4_Flythrough.json"
DEFAULT_OUT = os.path.join("..", "HBC_Stage9_4_Deliverables", "HORIZON_BC_STAGE_09_4.blend")
PREV_FRAMES = os.path.join("..", "HBC_Stage9_3_Deliverables", "previews_rev2", "frames_1920x1080")
MP4 = "HBC_S94_preview_1920x1080_60fps.mp4"
INTERIOR_MP4 = "HBC_S94_interior_17-22s_1920x1080_60fps.mp4"
CONTACT = "HBC_S94_contact_sheet_17-22s.png"
ROUTE_PNG = "HBC_S94_camera_route_top.png"
STILL_S = [17, 18, 19, 20, 21, 22]
BOUNDARY = ("B5_f1021", 960, 1080)          # >= 1 s each side of the 09.3 / 09.4 boundary
SLOW_TURN = ("turn", 1060, 1160)            # 17.65-19.3 s, whole left turn
SLOW_DESCENT_FIX = ("descent_0903", 900, 1020)   # complete re-export of the truncated 09.3 quarter-speed clip

# ---- camera route: geometric waypoints (world m) and a separate speed profile along the curve ----
WAYPOINTS = [(9.2, 27.3, 10.30),         # beside the supply-air main (y 28.2-29.2), columns D-2 / E-2 passing
             (11.1, 27.65, 10.30),       # starting the left turn
             (13.1, 29.2, 10.30),        # under the supply-air main
             (14.3, 31.9, 10.30),        # heading north, 0.9 m east of the SA branch duct at x 13.4
             (14.45, 35.0, 10.30),       # column E-3 2 m on the right
             (14.5, 39.0, 10.32),        # along the branch duct, trays and pipes
             (14.55, 41.6, 10.35),       # column F-3 2 m on the right: right turn begins
             (15.2, 43.9, 10.42),
             (16.6, 45.7, 10.55),        # west-wing inner face (x 17) between columns F-3 and G-3
             (18.9, 46.5, 10.75),        # in the north courtyard, facing the east wing across it
             (22.5, 46.6, 11.20)]        # beyond (Stage 09.5): keeps the curve defined to the end of the move
SPEED = [(17.5, 5.6), (18.2, 5.0), (18.8, 5.3), (19.6, 5.8), (20.5, 5.6), (21.3, 5.0), (21.983, 4.8)]  # (s, m/s)
CURVE_SIGMA = 1.0                             # m: curvature smoothing of the route along its length
YAW_LEAD, YAW_SIGMA = 0.30, 0.12              # view leads the path heading (s); Gaussian smoothing of the heading (s)
TILT_UP0 = (2.4, 1.2)                         # +deg over the first 1.2 s (less floor, services higher in frame)
TILT_RISE = (21.15, 4.5, 9.0)                 # start time (s), +deg at 1320, rate at 1320 (deg/s): upward movement
CLEAR_R = 0.6

# ---- progressive reveal of the other floors ----
P_FRONT = (29.5, 52.0)                        # north courtyard: the building assembles from the courtyard outward
K_DZ = 1.5                                    # vertical distance from L03 counts 1.5 x
Z_UP, Z_DN = 12.35, 8.15                      # L03 storey band (L04 soffit, L03 slab underside)
T_FRONT = (18.0, 21.75)                       # front from the nearest to the farthest element (s), smootherstep
REVEAL_LEVELS = ("L01", "L02", "L04", "L05", "L06", "RF")
REVEAL_GROUPS = set(s93.REVEAL_GROUPS) | {"ARCH_ROOF"}
MARKERS = [("S94_FLYTHROUGH", F0), ("S94_TURN", 1080), ("S94_NORTH", 1140), ("S94_COURTYARD_APPROACH", 1260),
           ("S95_START", F1 + 1)]


def t_of(f):
    return (np.asarray(f, float) - 1.0) / FPS


def smoother(x):
    return s93.smoother(x)


# =============================================================================
# 1. CAMERA
# =============================================================================
def scene_state(cam):
    """Evaluated camera curves at frames 1016-1020: position, velocity, acceleration, angles and their rates."""
    fcs = {(fc.data_path, fc.array_index): fc for fc in s92.fcurves(cam)}
    fr = np.arange(F_PREV - 4, F_PREV + 1)
    loc = np.array([[fcs[("location", i)].evaluate(f) for i in range(3)] for f in fr])
    rot = np.array([[fcs[("rotation_euler", i)].evaluate(f) for i in range(3)] for f in fr])
    h = 1.0 / FPS

    def d1(a):
        return (3 * a[-1] - 4 * a[-2] + a[-3]) / (2 * h)

    def d2(a):
        return (2 * a[-1] - 5 * a[-2] + 4 * a[-3] - a[-4]) / (h * h)

    return {"loc": loc[-1], "vel": d1(loc), "acc": d2(loc), "rot": rot[-1], "rot_rate": d1(rot),
            "rot_acc": d2(rot), "lens": cam.data.lens, "clip_start": cam.data.clip_start}


def _hermite_curve(st):
    """C2 geometric curve through the waypoints (quintic Hermite in chord-length parameter; unit tangents along the
    central chord, curvature terms from their central differences); starts on the 09.3 direction of travel with no
    curvature. Returns a dense arc-length table."""
    W = [np.array(st["loc"])] + [np.array(w, float) for w in WAYPOINTS]
    u = np.concatenate([[0.0], np.cumsum([np.linalg.norm(W[k + 1] - W[k]) for k in range(len(W) - 1)])])
    T = [np.array(st["vel"]) / np.linalg.norm(st["vel"])]
    for k in range(1, len(W) - 1):
        c = W[k + 1] - W[k - 1]
        T.append(c / np.linalg.norm(c))
    c = W[-1] - W[-2]
    T.append(c / np.linalg.norm(c))
    A = [np.zeros(3)] + [(T[k + 1] - T[k - 1]) / (u[k + 1] - u[k - 1]) for k in range(1, len(W) - 1)] + [np.zeros(3)]
    ud = np.linspace(0.0, u[-1], 40001)
    pts = np.stack([s93.piecewise(ud, [(u[k], W[k][j], T[k][j], A[k][j]) for k in range(len(W))])
                    for j in range(3)], axis=1)
    S = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    # curvature smoothing along the arc length (Gaussian, CURVE_SIGMA): no curvature peaks at the waypoints;
    # straight run-in along the 09.3 direction, so the start point and direction stay exact
    ds = 0.01
    su = np.arange(0.0, S[-1], ds)
    pu = np.stack([np.interp(su, S, pts[:, j]) for j in range(3)], axis=1)
    sig = CURVE_SIGMA / ds
    ker = np.exp(-0.5 * (np.arange(-int(4 * sig), int(4 * sig) + 1) / sig) ** 2)
    ker /= ker.sum()
    h = len(ker) // 2
    k = np.arange(1, h + 1)[:, None] * ds
    t_end = (pu[-1] - pu[-2]) / np.linalg.norm(pu[-1] - pu[-2])
    pad = np.concatenate([pu[0] - T[0] * k[::-1], pu, pu[-1] + t_end * k])
    sm = np.stack([np.convolve(pad[:, j], ker, mode="valid") for j in range(3)], axis=1)
    sm -= (sm[0] - pu[0]) * (1.0 - smoother(su / 3.0))[:, None]
    S2 = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(sm, axis=0), axis=1))])
    return sm, S2, W


def flight_path(st):
    """Camera = curve(s(t)): s(t) integrates a C2 speed profile (starts with the 09.3 speed and its rate of
    change at 1020); yaw follows the travel heading slightly ahead (smoothed); tilt eases up a little, then starts
    the upward look at the end."""
    pts, S, W = _hermite_curve(st)
    t0, t1 = float(t_of(F_PREV)), float(t_of(F1))
    v0 = float(np.linalg.norm(st["vel"]))
    a0 = float(np.dot(st["acc"], st["vel"]) / v0)
    ts = [t0] + [x for x, _v in SPEED]
    vs = [v0] + [v for _x, v in SPEED]
    m, acc = s93.knot_slopes(ts, vs, a0, 0.0)
    tg = t0 + np.arange(0, int(round((t1 - t0) * 240)) + 1) / 240.0      # frame times are every 4th sample
    vg = s93.piecewise(tg, [(ts[k], vs[k], m[k], acc[k] if 0 < k < len(ts) - 1 else 0.0) for k in range(len(ts))])
    sg = np.concatenate([[0.0], np.cumsum((vg[1:] + vg[:-1]) / 2.0 * np.diff(tg))])
    if sg[-1] > S[-1]:
        raise RuntimeError("speed profile runs past the end of the route curve")
    pos_g = np.stack([np.interp(sg, S, pts[:, j]) for j in range(3)], axis=1)
    vel_g = np.gradient(pos_g, tg, axis=0)
    head = np.unwrap(np.arctan2(vel_g[:, 1], vel_g[:, 0]))
    lead = np.interp(tg + YAW_LEAD, tg, head, right=head[-1])
    sig = YAW_SIGMA * 240.0
    ker = np.exp(-0.5 * (np.arange(-int(4 * sig), int(4 * sig) + 1) / sig) ** 2)
    ker /= ker.sum()
    h = len(ker) // 2
    pad = np.concatenate([np.full(h, lead[0]), lead, lead[-1] + (lead[-1] - lead[-2]) * np.arange(1, h + 1)])
    yaw_g = np.convolve(pad, ker, mode="valid")
    yaw0 = float(st["rot"][2] + math.pi / 2)
    w = smoother((tg - t0) / 0.5)                       # yaw rate / accel exactly as in 09.3 at 1020 (zero)
    yaw_g = yaw0 + w * (yaw_g - yaw_g[0])
    idx = np.arange(0, len(tg), 4)
    tf, loc, yaw = tg[idx], pos_g[idx], yaw_g[idx]
    tilt = st["rot"][0] + math.radians(TILT_UP0[0]) * smoother((tf - t0) / TILT_UP0[1])
    tr, up, rate = TILT_RISE
    tilt = tilt + s93.quintic(tf, tr, t1, 0.0, 0.0, 0.0, math.radians(up), math.radians(rate), 0.0)
    rot = np.stack([tilt, np.zeros_like(tilt), -math.pi / 2 + yaw], axis=1)
    knots = []
    for x, v in zip(ts, vs, strict=True):
        k = int(round((x - t0) * 240))
        d = vel_g[k]
        knots.append({"frame": int(round(x * FPS + 1)), "s": round(x, 3), "speed_m_s": round(v, 2),
                      "camera": [round(float(c), 3) for c in pos_g[k]],
                      "heading_deg": round(math.degrees(math.atan2(d[1], d[0])), 1),
                      "distance_m": round(float(sg[k]), 2)})
    return {"frames": np.arange(F_PREV, F1 + 1), "loc": loc, "rot": rot, "tilt": tilt, "yaw": yaw,
            "knots": knots, "waypoints": [[round(float(c), 3) for c in w_] for w_ in W],
            "length_m": round(float(sg[-1]), 2), "curve_length_m": round(float(S[-1]), 2)}


def key_camera(cam, path):
    for k, f in enumerate(path["frames"]):
        if f <= F_PREV:
            continue
        cam.location = tuple(path["loc"][k])
        cam.rotation_euler = tuple(path["rot"][k])
        cam.keyframe_insert("location", frame=int(f))
        cam.keyframe_insert("rotation_euler", frame=int(f))
    for fc in s92.fcurves(cam):
        if fc.data_path in ("location", "rotation_euler"):
            for kp in fc.keyframe_points:
                if kp.co[0] > F_PREV - 0.5:
                    kp.interpolation = "BEZIER"
                    kp.handle_left_type = kp.handle_right_type = "AUTO_CLAMPED"
            fc.extrapolation = "CONSTANT"
            fc.update()


def keyed_series(cam, fa, fb):
    fcs = {(fc.data_path, fc.array_index): fc for fc in s92.fcurves(cam)}
    fr = np.arange(fa, fb + 1)
    loc = np.array([[fcs[("location", i)].evaluate(f) for i in range(3)] for f in fr])
    rot = np.array([[fcs[("rotation_euler", i)].evaluate(f) for i in range(3)] for f in fr])
    return fr, loc, rot


def motion_report(cam):
    """From the keyed curves (what renders): speeds, accelerations, angular rates over 09.4 and the per-frame
    continuity at the 1020 / 1021 boundary (first and second differences either side)."""
    fr, loc, rot = keyed_series(cam, 990, F1)
    h = 1.0 / FPS
    v = np.diff(loc, axis=0) / h                        # v[i] between fr[i] and fr[i+1]
    a = np.diff(v, axis=0) / h
    jerk = np.diff(a, axis=0) / h
    sp = np.linalg.norm(v, axis=1)
    rr = np.degrees(np.diff(rot, axis=0)) / h
    ra = np.diff(rr, axis=0) / h
    i0 = int(np.where(fr == F_PREV)[0][0])
    m = fr[1:] > F_PREV                                  # segments inside 09.4 (and the one entering 1021)
    ma = fr[1:-1] >= F_PREV
    bd = {"speed_m_s": [round(float(x), 3) for x in sp[i0 - 3:i0 + 4]],
          "accel_m_s2": [round(float(np.linalg.norm(x)), 3) for x in a[i0 - 3:i0 + 3]],
          "tilt_rate_deg_s": [round(float(x), 3) for x in rr[i0 - 3:i0 + 4, 0]],
          "yaw_rate_deg_s": [round(float(x), 3) for x in rr[i0 - 3:i0 + 4, 2]],
          "max_step_change_speed_m_s": round(float(np.abs(np.diff(sp[i0 - 3:i0 + 4])).max()), 4),
          "max_step_change_accel_m_s2": round(float(np.abs(np.diff(np.linalg.norm(a[i0 - 3:i0 + 3], axis=1)))
                                                    .max()), 4),
          "max_step_change_rate_deg_s": round(float(np.abs(np.diff(rr[i0 - 3:i0 + 4], axis=0)).max()), 4)}
    sec = {}
    for f in (1021, 1050, 1080, 1110, 1140, 1170, 1185, 1200, 1230, 1260, 1290, 1319):
        k = int(np.where(fr == f)[0][0])
        sec[str(f)] = {"speed_m_s": round(float(sp[k]), 2),
                       "heading_deg": round(math.degrees(math.atan2(v[k, 1], v[k, 0])), 1),
                       "yaw_deg": round(math.degrees(rot[k, 2]) + 90.0, 1), "tilt_deg": round(math.degrees(rot[k, 0]),
                                                                                              1)}
    return {"boundary_f1020_f1021": bd, "samples": sec,
            "speed_m_s_range": [round(float(sp[m].min()), 2), round(float(sp[m].max()), 2)],
            "max_accel_m_s2": round(float(np.linalg.norm(a[ma], axis=1).max()), 2),
            "max_accel_frame": int(fr[1:-1][ma][int(np.argmax(np.linalg.norm(a[ma], axis=1)))]),
            "max_jerk_m_s3": round(float(np.linalg.norm(jerk[fr[1:-2] > F_PREV], axis=1).max()), 1),
            "max_yaw_rate_deg_s": round(float(np.abs(rr[m, 2]).max()), 1),
            "max_tilt_rate_deg_s": round(float(np.abs(rr[m, 0]).max()), 1),
            "max_yaw_accel_deg_s2": round(float(np.abs(ra[ma, 2]).max()), 1),
            "max_roll_deg": round(float(np.degrees(np.abs(rot[fr >= F_PREV, 1]).max())), 3),
            "lens_mm": cam.data.lens, "frames_slower_than_3_m_s": int((sp[m] < 3.0).sum())}


# =============================================================================
# 2. PROGRESSIVE REVEAL OF THE OTHER FLOORS
# =============================================================================
def reveal_objects():
    out, multi, skipped = OrderedDict((lv, []) for lv in REVEAL_LEVELS), [], 0
    for ob in bpy.data.objects:
        lv, g = ob.get("HBC_VIS_LEVEL"), ob.get("HBC_VIS_GROUP")
        if lv not in out or g not in REVEAL_GROUPS or ob.type != "MESH":
            continue
        if any(any(k in c.name.upper() for k in s93.SKIP_COLL) for c in ob.users_collection):
            skipped += 1
            continue
        bb = s91.bbw(ob)
        if bb[5] - bb[2] > s93.MULTI_STOREY_M:          # full-height risers: their parts would float, kept hidden
            multi.append(ob.name)
            continue
        out[lv].append(ob)
    return out, multi, skipped


def e_range(ob):
    """Reveal measure e = horizontal distance to P_FRONT + K_DZ x vertical distance from the L03 band: min from the
    mesh vertices (bounding box if the object has modifiers), max from the bounding box (conservative)."""
    bb = s91.bbw(ob)
    lo_bb, hi = _e_bbox(bb)
    if ob.modifiers or ob.type != "MESH" or not len(ob.data.vertices):
        return lo_bb, hi
    me = ob.data
    co = np.empty(len(me.vertices) * 3, np.float32)
    me.vertices.foreach_get("co", co)
    mw = np.array(s91.p5.world_matrix(ob))         # Stage 05 method: stored matrix_world is stale for hidden
    w = co.reshape(-1, 3) @ mw[:3, :3].T + mw[:3, 3]
    e = np.hypot(w[:, 0] - P_FRONT[0], w[:, 1] - P_FRONT[1]) + K_DZ * np.maximum(
        np.maximum(w[:, 2] - Z_UP, Z_DN - w[:, 2]), 0.0)
    return float(e.min()), hi


def _e_bbox(bb):
    px, py = P_FRONT
    dx = max(bb[0] - px, 0.0, px - bb[3])
    dy = max(bb[1] - py, 0.0, py - bb[4])
    far = max(math.hypot(x - px, y - py) for x in (bb[0], bb[3]) for y in (bb[1], bb[4]))
    dz0 = max(bb[2] - Z_UP, Z_DN - bb[5], 0.0)
    dz1 = max(bb[5] - Z_UP, Z_DN - bb[2], 0.0)
    return math.hypot(dx, dy) + K_DZ * dz0, far + K_DZ * dz1


def front_curve(e_lo, e_hi):
    f = np.arange(1, PROJECT_END + 1)
    u = (t_of(f) - T_FRONT[0]) / (T_FRONT[1] - T_FRONT[0])
    r = e_lo + (e_hi - e_lo) * smoother(u)
    r[u <= 0] = -10.0                                    # nothing of the other floors before the front starts
    return f, r


def _math(N, L, op, a, b):
    n = N.new("ShaderNodeMath")
    n.operation = op
    for i, x in enumerate((a, b)):
        if isinstance(x, (int, float)):
            n.inputs[i].default_value = float(x)
        else:
            L.new(x, n.inputs[i])
    return n.outputs[0]


def front_group(fr, rv):
    ng = bpy.data.node_groups.new("S94_REVEAL_FRONT", "ShaderNodeTree")
    ng.interface.new_socket("Shown", in_out="OUTPUT", socket_type="NodeSocketFloat")
    ng.interface.new_socket("Visible", in_out="OUTPUT", socket_type="NodeSocketFloat")
    N, L = ng.nodes, ng.links
    go = N.new("NodeGroupOutput")
    geo, sep, cmb = N.new("ShaderNodeNewGeometry"), N.new("ShaderNodeSeparateXYZ"), N.new("ShaderNodeCombineXYZ")
    L.new(geo.outputs["Position"], sep.inputs[0])
    L.new(sep.outputs["X"], cmb.inputs["X"])
    L.new(sep.outputs["Y"], cmb.inputs["Y"])
    dist = N.new("ShaderNodeVectorMath")
    dist.operation = "DISTANCE"
    L.new(cmb.outputs[0], dist.inputs[0])
    dist.inputs[1].default_value = (*P_FRONT, 0.0)
    up = _math(N, L, "SUBTRACT", sep.outputs["Z"], Z_UP)
    dn = _math(N, L, "SUBTRACT", Z_DN, sep.outputs["Z"])
    dz = _math(N, L, "MAXIMUM", _math(N, L, "MAXIMUM", up, dn), 0.0)
    e = N.new("ShaderNodeMath")
    e.operation = "MULTIPLY_ADD"
    L.new(dz, e.inputs[0])
    e.inputs[1].default_value = K_DZ
    L.new(dist.outputs["Value"], e.inputs[2])
    r = N.new("ShaderNodeValue")
    r.name = r.label = "R"
    shown = _math(N, L, "GREATER_THAN", r.outputs[0], e.outputs[0])
    at = N.new("ShaderNodeAttribute")
    at.attribute_type, at.attribute_name = "OBJECT", "s94_on"
    vis = _math(N, L, "MAXIMUM", _math(N, L, "SUBTRACT", 1.0, at.outputs["Fac"]), shown)
    L.new(shown, go.inputs["Shown"])
    L.new(vis, go.inputs["Visible"])
    for f, x in zip(fr, rv, strict=True):
        if f < F0 - 2 or f > F1 + 2:
            continue
        r.outputs[0].default_value = float(x)
        r.outputs[0].keyframe_insert("default_value", frame=int(f))
    for fc in s92.fcurves(ng):
        s92.shape(fc, "LINEAR")
    r.outputs[0].default_value = -10.0
    return ng


def patch_materials(objs, ng):
    """Every material of a revealed object: surface -> mix(transparent, surface, Visible). L03 objects using the
    same materials have no s94_on property (Visible = 1): unchanged. The 09.3 section-clip copies of L03 get
    'cut OR front passed', so hanger rods and rainwater stacks are restored with the L04 slab."""
    mats = OrderedDict()
    for ob in objs:
        for sl in ob.material_slots:
            if sl.material is not None:
                mats[sl.material.name] = sl.material
    done, skipped = [], []
    for m in mats.values():
        nt = m.node_tree if m.use_nodes else None
        out = next((n for n in nt.nodes if n.type == "OUTPUT_MATERIAL" and n.is_active_output), None) if nt else None
        if out is None or not out.inputs["Surface"].links:
            skipped.append(m.name)
            continue
        src = out.inputs["Surface"].links[0].from_socket
        g, tr, mx = nt.nodes.new("ShaderNodeGroup"), nt.nodes.new("ShaderNodeBsdfTransparent"), \
            nt.nodes.new("ShaderNodeMixShader")
        g.node_tree = ng
        nt.links.new(g.outputs["Visible"], mx.inputs[0])
        nt.links.new(tr.outputs[0], mx.inputs[1])
        nt.links.new(src, mx.inputs[2])
        nt.links.new(mx.outputs[0], out.inputs["Surface"])
        done.append(m.name)
    clips = []
    for m in bpy.data.materials:
        if "_S93_CLIP_" not in m.name or not m.node_tree:
            continue
        nt = m.node_tree
        mx = next(n for n in nt.nodes if n.type == "MIX_SHADER" and n.inputs[0].links
                  and n.inputs[0].links[0].from_node.type == "MATH")
        lt = mx.inputs[0].links[0].from_socket
        g = nt.nodes.new("ShaderNodeGroup")
        g.node_tree = ng
        mxx = nt.nodes.new("ShaderNodeMath")
        mxx.operation = "MAXIMUM"
        nt.links.new(lt, mxx.inputs[0])
        nt.links.new(g.outputs["Shown"], mxx.inputs[1])
        nt.links.new(mxx.outputs[0], mx.inputs[0])
        clips.append(m.name)
    return {"materials_patched": len(done), "materials_skipped": skipped, "l03_clip_copies_linked": clips}


def reveal_floors(levels, fr, rv):
    """Object side: s94_on = 1, no sun shadow, hide_render keyed off one frame before the front reaches the object
    (shared actions per 5-frame bucket, as the 09.3 reveal)."""
    rows, buckets = [], OrderedDict()
    for lv, obs in levels.items():
        for ob in obs:
            lo, hi = e_range(ob)
            hit = np.where((fr >= F0) & (rv > lo - 0.05))[0]
            if not len(hit):
                raise RuntimeError(f"{ob.name}: not reached by the reveal front")
            f_on = max(F0, int(fr[hit[0]]) - 1)
            b = max(F0, f_on - (f_on - F0) % 5)
            buckets.setdefault(b, []).append(ob)
            rows.append((lv, ob, lo, hi, f_on))
            ob["s94_on"] = 1.0
            ob.visible_shadow = False
    acts = {}
    for b, obs in buckets.items():
        first = obs[0]
        first.hide_render = True
        first.keyframe_insert("hide_render", frame=F0 - 1)
        first.hide_render = False
        first.keyframe_insert("hide_render", frame=b)
        ad = first.animation_data
        act, slot = ad.action, ad.action_slot
        act.name = f"S94_REVEAL_F{b:04d}"
        for fc in s92.fcurves(first):
            s92.shape(fc, "CONSTANT")
        for ob in obs[1:]:
            ad2 = ob.animation_data_create()
            ad2.action = act
            with contextlib.suppress(AttributeError, TypeError):
                ad2.action_slot = slot
        acts[b] = len(obs)
    return rows, acts


# =============================================================================
# 3. CHECKS
# =============================================================================
def _tris(ob, dg, use_basis):
    me, oe = None, None
    if ob.modifiers:
        with contextlib.suppress(RuntimeError, ReferenceError):
            oe = ob.evaluated_get(dg)
            me = oe.to_mesh()
    src = me if me is not None else ob.data
    src.calc_loop_triangles()
    mw = ob.matrix_basis if use_basis else s91.p5.world_matrix(ob)
    vs = [mw @ v.co for v in src.vertices]
    tris = [tuple(t.vertices) for t in src.loop_triangles]
    if me is not None:
        oe.to_mesh_clear()
    return vs, tris


def clearance(path, l03, levels):
    """Camera positions 1021-1320 against the visible geometry in its final state (L03 incl. rods / stacks
    restored, revealed floors): nearest distance per frame and ray test of every frame step."""
    from mathutils.bvhtree import BVHTree
    m = path["frames"] >= F0
    loc = path["loc"][m]
    lo, hi = loc.min(axis=0) - 6.0, loc.max(axis=0) + 6.0
    dg = bpy.context.evaluated_depsgraph_get()
    V, T, own = [], [], []
    cand = [(o, True) for v in l03.values() for o in v] + [(o, False) for v in levels.values() for o in v]
    for ob, basis in cand:
        bb = np.array(s91.bbw(ob))
        if np.any(bb[3:] < lo) or np.any(bb[:3] > hi):
            continue
        vs, tris = _tris(ob, dg, basis)
        b0 = len(V)
        V += vs
        T += [tuple(b0 + i for i in t) for t in tris]
        own += [ob.name] * len(tris)
    tree = BVHTree.FromPolygons(V, T)
    dmin, near, hits = np.full(len(loc), np.inf), [None] * len(loc), []
    for k, p in enumerate(loc):
        h = tree.find_nearest(Vector(p), 20.0)
        if h[0] is not None:
            dmin[k], near[k] = h[3], own[h[2]]
        if k:
            a, b = Vector(loc[k - 1]), Vector(p)
            d = b - a
            hh = tree.ray_cast(a, d.normalized(), d.length)
            if hh[0] is not None:
                hits.append({"frame": int(F0 + k), "object": own[hh[2]]})
    i = int(np.argmin(dmin))
    close = sorted({near[k] for k in range(len(loc)) if dmin[k] < 1.2})
    return {"frames": [F0, F1], "triangles_tested": len(T), "radius_m": CLEAR_R,
            "min_distance_m": round(float(dmin[i]), 3), "at_frame": int(F0 + i), "nearest_object": near[i],
            "frames_below_radius": int((dmin < CLEAR_R).sum()), "objects_within_1_2_m": close[:30],
            "step_ray_hits": hits[:20], "n_step_ray_hits": len(hits),
            "min_distance_per_10_frames": [round(float(x), 2) for x in dmin[::10]],
            "near_clip_m": bpy.data.objects[CAM].data.clip_start,
            "ok": bool(dmin.min() > CLEAR_R and not hits)}


def reveal_report(rows, fr, rv, acts, levels, multi):
    lo = np.array([r[2] for r in rows])
    hi = np.array([r[3] for r in rows])
    per = OrderedDict((lv, len(v)) for lv, v in levels.items())
    sel = (fr >= F0) & (fr <= F1)
    shown = [(int(f), round(float((hi < r).mean()), 4), round(float((lo < r).mean()), 4)) for f, r in
             zip(fr[sel][::30], rv[sel][::30], strict=True)]
    fin = np.where((fr >= F0) & (rv >= hi.max()))[0]
    dr = np.diff(rv[sel & (rv >= lo.min() - 0.5)]) * FPS
    return OrderedDict([
        ("method", "material clip in one shared node group S94_REVEAL_FRONT: shown where horizontal distance to "
                   f"{list(P_FRONT)} + {K_DZ} x vertical distance from the L03 band ({Z_DN}-{Z_UP}) < R(t); "
                   "objects keep their meshes, IDs and materials (one mix node added)"),
        ("objects_by_level", per), ("objects_total", int(sum(per.values()))),
        ("multi_storey_kept_hidden", multi + ["HVAC_RiserFloorBrackets_SUP-WE-L02-L06-03465 (09.3)"]),
        ("front_frames", [int(fr[np.where(rv > lo.min())[0][0]]), int(fr[fin[0]]) if len(fin) else None]),
        ("front_R_m", [round(float(lo.min()), 2), round(float(hi.max()), 2)]),
        ("front_speed_max_m_s", round(float(dr.max()), 1)),
        ("R_before_f1021", float(rv[fr == F_PREV][0])),
        ("fraction_complete_and_started_every_30_frames", shown),
        ("all_complete_by_frame", int(fr[fin[0]]) if len(fin) else None),
        ("hide_render_actions", {str(k): v for k, v in acts.items()}),
        ("sun_shadows", "revealed floors cast none (visible_shadow off): L03 lighting unchanged")])


# =============================================================================
# 4. BUILD
# =============================================================================
def build(a):
    t0 = time.time()
    src = bpy.data.filepath
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or HERE, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    cam = bpy.data.objects.get(CAM)
    if cam is None or bpy.data.node_groups.get("S94_REVEAL_FRONT"):
        raise RuntimeError("Open the Stage 09.3 REV2 file (CAM_S93_3D present, Stage 09.4 not yet built).")
    sc = bpy.context.scene
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    keys_before = {(fc.data_path, fc.array_index): [tuple(kp.co) for kp in fc.keyframe_points if kp.co[0] <= F_PREV]
                   for fc in s92.fcurves(cam)}
    st = scene_state(cam)
    path = flight_path(st)
    key_camera(cam, path)
    keys_after = {(fc.data_path, fc.array_index): [tuple(kp.co) for kp in fc.keyframe_points if kp.co[0] <= F_PREV]
                  for fc in s92.fcurves(cam)}
    l03, _hid, _sk, _multi = s93.l03_objects()
    levels, multi, skipped = reveal_objects()
    objs = [o for v in levels.values() for o in v]
    lo_hi = [e_range(o) for o in objs]
    e_lo, e_hi = min(x[0] for x in lo_hi) - 0.5, max(x[1] for x in lo_hi) + 0.5
    fr, rv = front_curve(e_lo, e_hi)
    ng = front_group(fr, rv)
    mats = patch_materials(objs, ng)
    rows, acts = reveal_floors(levels, fr, rv)
    for nm, f in MARKERS:
        if sc.timeline_markers.get(nm) is None:
            sc.timeline_markers.new(nm, frame=f)
    checks = OrderedDict()
    checks["start_state_f1020"] = {"location": [round(float(x), 4) for x in st["loc"]],
                                   "velocity_m_s": [round(float(x), 4) for x in st["vel"]],
                                   "acceleration_m_s2": [round(float(x), 4) for x in st["acc"]],
                                   "rotation_deg": [round(math.degrees(x), 4) for x in st["rot"]],
                                   "rotation_rate_deg_s": [round(math.degrees(x), 4) for x in st["rot_rate"]],
                                   "lens_mm": st["lens"], "clip_start_m": st["clip_start"],
                                   "height_above_floor_m": round(float(st["loc"][2] - s91.FFL), 3)}
    checks["keys_1_to_1020_unchanged"] = keys_before == keys_after
    checks["camera_motion"] = motion_report(cam)
    checks["camera_clearance"] = clearance(path, l03, levels)
    checks["reveal"] = reveal_report(rows, fr, rv, acts, levels, multi)
    checks["reveal"]["skipped_issue_collections"] = skipped
    checks["materials"] = mats
    checks["active_camera_markers"] = {m.name: m.camera.name for m in sc.timeline_markers if m.camera}
    end = {"frame": F1, "location": [round(float(x), 3) for x in path["loc"][-1]],
           "rotation_deg": [round(math.degrees(x), 2) for x in path["rot"][-1]],
           "velocity_m_s": [round(float(x), 3) for x in (path["loc"][-1] - path["loc"][-2]) * FPS],
           "tilt_rate_deg_s": round(math.degrees(float(path["tilt"][-1] - path["tilt"][-2])) * FPS, 2)}
    J = OrderedDict([
        ("stage", STAGE), ("title", "Cinematic interior MEP flythrough"),
        ("source_blend", os.path.basename(src)), ("output_blend", os.path.basename(out)),
        ("timeline", {"fps": FPS, "project_frames": PROJECT_END, "stage_frames": [F0, F1], "seconds": [17.0, 22.0],
                      "frames_1_1020": "unchanged (Stage 09.3 REV2 keys; approved renders reused)"}),
        ("reference_events_recording_s", {
            "note": "phone recording runs about 1-1.5 s ahead of the animation it shows",
            "forward_flight_under_ducts": [16.2, 19.2], "whip_turn_past_column": [19.25, 19.75],
            "continued_flight": [19.75, 20.4], "exit_under_upper_slab": [20.5, 20.75],
            "courtyard_look_up": [20.75, 22.0]}),
        ("segments", [{"frames": [1021, 1080], "s": [17.0, 18.0], "what": "forward flight east beside the "
                       "supply-air main, columns D-2 / E-2 passing"},
                      {"frames": [1080, 1140], "s": [18.0, 19.0], "what": "left turn under the main (heading 0 -> "
                       "~90 deg)"},
                      {"frames": [1140, 1260], "s": [19.0, 21.0], "what": "north along the SA branch duct x 13.4, "
                       "columns E-3 / F-3 passing on the right"},
                      {"frames": [1260, 1320], "s": [21.0, 22.0], "what": "right turn and exit through the "
                       "west-wing inner face (x 17) into the north courtyard, ending toward the east wing; rising, "
                       "tilting up"}]),
        ("route", {"knots": path["knots"], "waypoints": path["waypoints"], "flown_m": path["length_m"],
                   "yaw": f"path heading {YAW_LEAD} s ahead, Gaussian {YAW_SIGMA} s",
                   "tilt": f"+{TILT_UP0[0]} deg over {TILT_UP0[1]} s, then +{TILT_RISE[1]} deg from {TILT_RISE[0]} s",
                   "why_not_R2": "09.3 REV2 entered from the west (heading +x). Straight on, the central core "
                                 "blocks the link and the bay x 17-25 is closed at y 38.5 by the WC duct panel; a "
                                 "draft of that route faced the core wall and sparse services. The west-wing bay "
                                 "x 8.4-16.8 runs under the SA branch ducts (along y) to the north courtyard.",
                   "timing_vs_brief": "turn 18.0-19.0 s instead of 19.5-20.5 s: the wing bay is reached 1 s after "
                                      "frame 1020 at the inherited speed; the second segment is longer (2.25 s)"}),
        ("end_state_frame_1320", end),
        ("checks", checks),
        ("known_limitations", [
            "Revealed floors cast no sun shadows (keeps the approved L03 lighting); facades, beams and site stay "
            "hidden as in 09.3 (exposed-structure look).",
            "Unlevelled riser and roof-plant support objects (shafts) are not shown; the two full-height MCW risers "
            "and the L02-L06 riser bracket object stay hidden.",
            "The reveal front is a hard clip edge (no fade): elements are cut along a moving curved surface while "
            "the floors assemble (about 3.7 s).",
            "No ceilings: above the services the L04 soffit appears with the front.",
            "Columns E-3 / F-3 pass about 2 m to the right (strong parallax, intended).",
            "No ground plane in the courtyard: the site plane (900 m) is not revealed, the bright backdrop shows "
            "below the floors (decision left to Stage 09.5)."]),
        ("open_items_carried", OrderedDict([
            ("stage_03_3", {"trapeze_support_pairs_intersecting": 24, "proposed_openings": 28, "anchor_details": 96}),
            ("stage_04_openings", 18), ("stage_05_openings", 2), ("stage_06_openings", 19),
            ("note", "Visualization model only - not for construction, not certified.")])),
        ("build_s", round(time.time() - t0, 1))])
    os.makedirs(rep_dir, exist_ok=True)
    js = json.dumps(J, indent=1, ensure_ascii=False, default=float)
    with open(os.path.join(rep_dir, TXT_J), "w", encoding="utf-8") as fh:
        fh.write(js)
    print("Stage 09.4: checks", json.dumps({k: checks[k] for k in ("start_state_f1020", "keys_1_to_1020_unchanged",
                                                                   "camera_motion", "camera_clearance")},
                                           default=float))
    print("Stage 09.4: reveal", json.dumps(checks["reveal"], default=float)[:1500])
    sc["HBC_S94_ANIMATION"] = f"frames {F0}-{F1} at {FPS} fps: interior flythrough to the north courtyard opening"
    sc.frame_set(1)
    if a["save"]:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out, copy=True, compress=True)
    print(f"Stage 09.4: saved {out if a['save'] else '(no save)'} ({time.time() - t0:.1f} s)")


# =============================================================================
# 5. LOCAL PREVIEW (render of the saved file, nothing saved)
# =============================================================================
def ff(*args, cwd=None):
    subprocess.run([shutil.which("ffmpeg"), "-y", "-loglevel", "error", *args], check=True, cwd=cwd)


def probe_frames(mp4):
    r = subprocess.run([shutil.which("ffprobe"), "-v", "error", "-count_frames", "-select_streams", "v:0",
                        "-show_entries", "stream=nb_read_frames:format=duration", "-of", "json", mp4],
                       check=True, capture_output=True, text=True)
    d = json.loads(r.stdout)
    return int(d["streams"][0]["nb_read_frames"]), round(float(d["format"]["duration"]), 3)


def psnr(a, b, cwd):
    r = subprocess.run([shutil.which("ffmpeg"), "-i", a, "-i", b, "-lavfi", "psnr", "-f", "null", "-"],
                       capture_output=True, text=True, cwd=cwd)
    ln = [x for x in r.stderr.splitlines() if "average:" in x]
    v = ln[-1].split("average:")[1].split()[0] if ln else "nan"
    return 99.0 if v == "inf" else round(float(v), 2)


def quarter(seq, a, b, out_dir, name):
    """0.25x clip of source frames a..b (each native frame shown 4 times at 60 fps): normal clip first, then
    setpts; frame count, duration and the last frame are verified against the source PNGs."""
    cn = os.path.join(out_dir, f"{name}_normal.mp4")
    cq = os.path.join(out_dir, f"{name}_quarter_speed.mp4")
    ff("-framerate", str(FPS), "-start_number", str(a), "-i", seq, "-frames:v", str(b - a + 1), "-c:v", "libx264",
       "-crf", "14", "-pix_fmt", "yuv420p", cn)
    ff("-i", cn, "-vf", "setpts=4*PTS", "-r", str(FPS), "-c:v", "libx264", "-crf", "14", "-pix_fmt", "yuv420p", cq)
    n, dur = probe_frames(cq)
    last = os.path.join(out_dir, "_last.png")
    ff("-sseof", "-0.05", "-i", cq, "-frames:v", "1", "-update", "1", last)
    ok_last = psnr(last, seq % b, out_dir)
    prev = psnr(last, seq % (b - 1), out_dir)
    os.remove(last)
    return {"frames": [a, b], "normal": os.path.basename(cn), "quarter_speed": os.path.basename(cq),
            "quarter_frames": n, "quarter_duration_s": dur, "expected_duration_s": round(4 * (b - a + 1) / FPS, 3),
            "last_frame_psnr_vs_source_last": ok_last, "last_frame_psnr_vs_source_previous": prev,
            "complete": bool(n >= 4 * (b - a + 1) - 4 and ok_last > prev)}


def contact_sheet(seq, out_png, start, scale=(384, 216)):
    """0.25 s tiles 17.00-21.75 s plus frame 1320 (21.98 s, labelled 22.00), 7 x 3."""
    n0, nl = F0 - start, F1 - start
    lab = ("drawtext=fontfile='C\\:/Windows/Fonts/arialbd.ttf':text='%{eif\\:floor(17+n/4)\\:d}.%{eif\\:mod(n\\,4)*25"
           "\\:d\\:2} s':x=8:y=8:fontsize=18:fontcolor=white:box=1:boxcolor=0x161b21@0.85:boxborderw=4")
    sel = f"select='between(n\\,{n0}\\,{nl})*(not(mod(n-{n0}\\,15))+eq(n\\,{nl}))'"
    ff("-framerate", str(FPS), "-start_number", str(start), "-i", seq, "-vf",
       f"{sel},scale={scale[0]}:{scale[1]},{lab},tile=7x3:padding=4:margin=4:color=0x8c9399", "-frames:v", "1",
       out_png)


def route_image(sc, out):
    """Top-down Workbench view of L03 with the camera route (09.3 descent grey, 09.4 red, 1 s ticks)."""
    cam = bpy.data.objects[CAM]
    fr, loc, _rot = keyed_series(cam, 931, F1)
    l03, *_ = s93.l03_objects()
    keep = {o.name for v in l03.values() for o in v}
    for ob in bpy.data.objects:
        ob.hide_render = ob.name not in keep
    z = 13.4
    mats = {}
    for nm, col in (("S94_ROUTE_PREV", (0.45, 0.47, 0.5, 1)), ("S94_ROUTE", (0.86, 0.10, 0.12, 1)),
                    ("S94_TXT", (0.07, 0.08, 0.1, 1))):
        m = bpy.data.materials.new(nm)
        m.diffuse_color = col
        mats[nm] = m
    for nm, sel in (("S94_ROUTE_PREV", fr <= F_PREV), ("S94_ROUTE", fr >= F_PREV)):
        cu = bpy.data.curves.new(nm, "CURVE")
        cu.dimensions, cu.bevel_depth = "3D", 0.16
        sp = cu.splines.new("POLY")
        pts = loc[sel]
        sp.points.add(len(pts) - 1)
        for i, p in enumerate(pts):
            sp.points[i].co = (p[0], p[1], z, 1.0)
        ob = bpy.data.objects.new(nm, cu)
        ob.data.materials.append(mats[nm])
        sc.collection.objects.link(ob)
    for s in range(15, 23):
        f = min(int(s * FPS) + 1, F1)
        if f < fr[0]:
            continue
        p = loc[int(np.where(fr == f)[0][0])]
        bpy.ops.mesh.primitive_cylinder_add(radius=0.45, depth=0.05, location=(p[0], p[1], z + 0.2))
        dot = bpy.context.active_object
        dot.data.materials.append(mats["S94_TXT" if f <= F_PREV else "S94_ROUTE"])
        tc = bpy.data.curves.new(f"S94_T{s}", "FONT")
        tc.body, tc.size = f"{s} s", 1.25
        t = bpy.data.objects.new(f"S94_T{s}", tc)
        t.location = (p[0] + 0.7, p[1] + 0.6, z + 0.3)
        t.rotation_euler = (0.0, 0.0, -math.pi / 2)
        t.data.materials.append(mats["S94_TXT"])
        sc.collection.objects.link(t)
    cd = bpy.data.cameras.new("S94_TOP")
    cd.type, cd.ortho_scale = "ORTHO", 54.0
    top = bpy.data.objects.new("S94_TOP", cd)
    top.location, top.rotation_euler = (16.0, 34.0, 60.0), (0.0, 0.0, -math.pi / 2)
    sc.collection.objects.link(top)
    sc.camera = top
    for mk in sc.timeline_markers:
        mk.camera = None
    sc.render.engine = "BLENDER_WORKBENCH"
    sh = sc.display.shading
    sh.light, sh.color_type, sh.show_shadows, sh.show_cavity = "STUDIO", "MATERIAL", False, True
    sc.render.film_transparent = False
    sc.frame_set(F_PREV)
    sc.render.filepath = os.path.join(out, ROUTE_PNG)
    bpy.ops.render.render(write_still=True)
    return ROUTE_PNG


def render(argv):
    sc = bpy.context.scene
    if bpy.data.node_groups.get("S94_REVEAL_FRONT") is None:
        raise RuntimeError("Stage 09.4 file expected.")
    out = os.path.abspath(argv[argv.index("--render") + 1])
    samples = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 32
    os.makedirs(out, exist_ok=True)
    s92.engine_setup(sc, samples)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *RES, 100
    log = {"engine": "EEVEE", "samples": samples, "resolution": list(RES), "fps": FPS}
    prev = os.path.abspath(argv[argv.index("--prev-frames") + 1]) if "--prev-frames" in argv else \
        os.path.abspath(os.path.join(os.path.dirname(bpy.data.filepath), PREV_FRAMES))
    if "--bench" in argv:
        tt = {}
        for f in (1021, 1140, 1200, 1260, 1320):
            sc.frame_set(f)
            sc.render.filepath = os.path.join(out, f"bench_f{f:04d}.png")
            t = time.time()
            bpy.ops.render.render(write_still=True)
            tt[f] = round(time.time() - t, 2)
        log["bench_s_per_frame"] = tt
        print("Stage 09.4 bench:", json.dumps(log))
        return
    if "--draft" in argv:
        fa, fb = (int(argv[argv.index("--frames") + 1]), int(argv[argv.index("--frames") + 2])) \
            if "--frames" in argv else (961, F1)
        ddir = os.path.join(out, "draft_960x540")
        os.makedirs(ddir, exist_ok=True)
        sc.render.resolution_percentage, sc.eevee.taa_render_samples = 50, 16
        sc.frame_start, sc.frame_end = fa, fb
        sc.render.filepath = os.path.join(ddir, "f_####")
        t = time.time()
        bpy.ops.render.render(animation=True)
        log.update({"draft_frames": [fa, fb], "draft_render_s": round(time.time() - t, 1), "draft_samples": 16})
        seq = os.path.join(ddir, "f_%04d.png")
        ff("-framerate", str(FPS), "-start_number", str(fa), "-i", seq, "-c:v", "libx264", "-crf", "18", "-pix_fmt",
           "yuv420p", os.path.join(out, f"HBC_S94_draft_f{fa}-{fb}_960x540.mp4"))
        if fa <= F0 and fb >= F1:
            contact_sheet(seq, os.path.join(out, "HBC_S94_draft_contact_17-22s.png"), fa, (320, 180))
        print("Stage 09.4 draft:", json.dumps(log))
        return
    fdir = os.path.join(out, "frames_1920x1080")
    os.makedirs(fdir, exist_ok=True)
    sc.render.use_overwrite = "--overwrite" in argv
    # frames 1-1020 are reused from the approved 09.3 REV2 render; frame 1020 is re-rendered here as a check
    sc.frame_set(F_PREV)
    chk = os.path.join(out, "check_f1020_from_0904.png")
    sc.render.filepath = chk
    bpy.ops.render.render(write_still=True)
    log["f1020_psnr_vs_0903_rev2"] = psnr(chk, os.path.join(prev, f"f_{F_PREV:04d}.png"), out)
    sc.frame_start, sc.frame_end = F0, F1
    sc.render.filepath = os.path.join(fdir, "f_####")
    t = time.time()
    bpy.ops.render.render(animation=True)
    log.update({"frames": [F0, F1], "render_s": round(time.time() - t, 1)})
    log["s_per_frame"] = round(log["render_s"] / (F1 - F0 + 1), 3)
    # one numbered sequence 1-1320 (09.3 REV2 frames linked or copied, 09.4 frames rendered)
    adir = os.path.join(out, "frames_all_1920x1080")
    os.makedirs(adir, exist_ok=True)
    for f in range(1, F1 + 1):
        dst = os.path.join(adir, f"f_{f:04d}.png")
        if not os.path.exists(dst):
            srcp = os.path.join(prev if f <= F_PREV else fdir, f"f_{f:04d}.png")
            try:
                os.link(srcp, dst)
            except OSError:
                shutil.copyfile(srcp, dst)
    seq = os.path.join(adir, "f_%04d.png")
    t = time.time()
    ff("-framerate", str(FPS), "-i", seq, "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p",
       "-r", str(FPS), "-movflags", "+faststart", os.path.join(out, MP4))
    ff("-framerate", str(FPS), "-start_number", str(F0), "-i", seq, "-frames:v", str(F1 - F0 + 1), "-c:v",
       "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
       os.path.join(out, INTERIOR_MP4))
    log.update({"encode_s": round(time.time() - t, 1), "mp4": MP4, "mp4_frames_duration": probe_frames(
        os.path.join(out, MP4)), "interior_mp4": INTERIOR_MP4,
        "interior_frames_duration": probe_frames(os.path.join(out, INTERIOR_MP4))})
    stl = {}
    for s in STILL_S:
        f = min(int(round(s * FPS)) + 1, F1)
        name = f"HBC_S94_still_{s:02d}s_f{f:04d}.png"
        shutil.copyfile(seq % f, os.path.join(out, name))
        stl[name] = {"frame": f, "seconds": round((f - 1) / FPS, 3)}
    log["stills"] = stl
    contact_sheet(seq, os.path.join(out, CONTACT), 1)
    log["contact_sheet"] = {"file": CONTACT, "interval_s": 0.25, "tiles": 21,
                            "note": "20 tiles 17.00-21.75 s plus the last frame 1320 (21.98 s, labelled 22.00)"}
    clips = {}
    for name, a, b in (BOUNDARY, SLOW_TURN, SLOW_DESCENT_FIX):
        clips[name] = quarter(seq, a, b, out, f"HBC_S94_{name}_f{a}-{b}")
    log["clips"] = clips
    log["frame_difference"] = s93.frame_diff(os.path.join(out, MP4), os.path.join(out, "frame_diff_yavg.txt"))
    log["route_image"] = route_image(sc, out)
    rep = os.path.join(HERE, REPORT_DIR, TXT_J)
    if os.path.isfile(rep):
        with open(rep, encoding="utf-8") as fh:
            J = json.load(fh, object_pairs_hook=OrderedDict)
        J["preview"] = {**log, "output_dir": os.path.basename(out)}
        with open(rep, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(J, indent=1, ensure_ascii=False))
    print("Stage 09.4 preview:", json.dumps(log))


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if "--render" in argv:
        render(argv)
    elif "--route-only" in argv:
        bpy.context.scene.render.resolution_x, bpy.context.scene.render.resolution_y = RES
        route_image(bpy.context.scene, os.path.abspath(argv[argv.index("--route-only") + 1]))
    else:
        build(p4.parse_args(sys.argv))


if __name__ == "__main__":
    main()
