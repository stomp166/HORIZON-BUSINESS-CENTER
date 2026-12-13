"""HORIZON BUSINESS CENTER - Stage 09.3: BIM coordination review and continuous 2D-to-3D transition (L03).

Opens HORIZON_BC_STAGE_09_1.blend read-only, rebuilds the approved Stage 09.2 REV2 opening (frames 1-600) with the
09.3 refinements and continues the same shot to frame 1020 (60 fps master timeline of 2400 frames):

* Part A (frames 1-600): junction-accurate network graph - a branch, fitting or sprinkler head starts when the drawn
  route of its run reaches it, measured on the run's centre line (09.2 used the corner vertices of the run, so a head
  in the middle of a long pipe appeared when the pipe started); more technical annotation along the close-up flight
  (the Stage 09.1 detail tags and two more detail windows made with the 09.1 tag functions, typed in after their
  networks, faded out during the pull-back); MEP line colours darken slightly during the pull-back; the camera comes
  to rest on the full sheet and keeps a slow push-in instead of a hold.
* Part B (frames 601-840): coordination review of the documented L03 clash / clearance findings of the Stage 03
  correction records: issue circles at the recorded coordinates appear in detection order, genuinely resolved ones
  turn green in revision order, findings awaiting structural approval turn amber, open ones stay red; screen-fixed
  status panel with live counters; BEFORE/AFTER callouts S3-ISS-038 and S3-ISS-039 (S33-A029 is a roof support and
  is not shown on L03).
* Part C (frames 841-1020): progressive fades of panel, annotations, grid, legend, sheet and title block; at frame
  875, when only plan-level content is visible, the orthographic camera hands over to a perspective camera matched
  at the plan plane (pixel-identical, same zoom rate); the paper dissolves, the camera tilts into perspective along
  the Stage 07 route R1 and the real L03 structure and MEP networks rise from the slab to their modelled height.

3D model geometry, materials and IDs are not changed: L03 objects get a hide_render key and a rise parent whose
scale is exactly 1 outside frames 861-999.

Build:
    blender -b HORIZON_BC_STAGE_09_1.blend --python-exit-code 1 -P horizon_bc_stage9_3_coordination.py -- \
        [--out PATH] [--reports DIR] [--no-fix --no-save]
Local preview of the saved file (nothing is saved):
    blender -b HORIZON_BC_STAGE_09_3.blend --python-exit-code 1 -P horizon_bc_stage9_3_coordination.py -- \
        --render DIR [--samples N] [--bench] [--frames A B]
"""

import contextlib
import importlib
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
from collections import OrderedDict

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
s92 = importlib.import_module("horizon_bc_stage9_2_drawing_animation")
s91, p4, p5 = s92.s91, s92.p4, s92.p5

# =============================================================================
# 0. CONSTANTS
# =============================================================================
STAGE = "9.3"
FPS, RES, PROJECT_END = s92.FPS, s92.RES, s92.PROJECT_END
F_A1, F_B0, F_B1, F_C0, F_C1 = s92.F_END, 601, 840, 841, 1020
F_H, F_REVEAL = 875, 861          # ortho -> perspective handover; 3D model enabled (collapsed under the paper)
COLL, CAM3D = "S93_COORDINATION", "CAM_S93_3D"
REPORT_DIR, TXT_J = "HBC_Stage9_3_Reports", "HBC_Stage9_3_Coordination.json"
BASELINE_J = "HBC_S93_sprinkler_baseline.json"
DEFAULT_OUT = os.path.join("..", "HBC_Stage9_3_Deliverables", "HORIZON_BC_STAGE_09_3.blend")
MP4, CONTACT = "HBC_S93_preview_1920x1080_60fps.mp4", "HBC_S93_contact_sheet.png"
STILL_S = [1, 3, 5, 8, 10, 11, 12, 13, 14, 15, 16, 17]
CLIPS = [("B1_f600", 540, 660), ("B2_f840", 780, 900), ("B3_f875_handover", 815, 935)]
CORR = "HBC_HeatingCooling_Corrections.json"
CLASH_RULES = ("H3", "H11")       # clash / clearance, coinciding supports (hard clash)
DISCLAIMER = ("AI-assisted conceptual BIM/MEP visualization - NOT for construction and not certified. Coordination "
              "markers show documented Stage 03 correction records of level L03; they are not a new clash check.")

# ---- camera (orthographic part: sheet uv centre + log ortho width; perspective part: target, distance, tilt, yaw) --
T_PEAK, T_B = 9.5, 14.0           # s: full sheet reached at rest; frame 841
O_B_RATIO, O_H = 0.96, 132.0      # ortho width at T_B (x full sheet), at the handover (m)
DLOG_B, DLOG_H = -0.012, -0.12    # zoom rate (log width / s) at T_B and at the handover
Z_PLANE = 8.42                    # plan content: paper 8.406 ... annotations 8.432
LENS, SENSOR = 35.0, 36.0
R1_END = ((-28.0, 6.0, 52.0), (20.0, 26.0, 9.5))  # Stage 07 route R1 end = R2 start (camera, look-at), checked clear
R2_NEXT = ((-6.0, -16.0, 26.0), (8.0, 10.0, 11.0))
END_V = {"target_m_s": 2.0, "log_dist_per_s": -0.10, "tilt_deg_s": 4.0, "yaw_deg_s": 6.0}

# ---- Part A ---------------------------------------------------------------------------------------------------------
DETAIL_EXTRA = [(0.0, -2.6), (12.0, 15.6)]  # sheet uv centres of two more 09.1-style detail windows (core, N wing)
TAG_DELAY, TAG_LAST = 12.0, 400.0           # frames after the networks around a tag are drawn; latest start
DETAIL_FADE = (430, 480)
CONTRAST_RAMP, LINE_K, FILL_K = (440, 540), 0.72, 0.88
NO_RAMP = {"DWG_INK", "DWG_INK_GREY", "DWG_MASK", "DWG_PAPER", "DWG_LEADER", "DWG_LED_FILL"}

# ---- Part B ---------------------------------------------------------------------------------------------------------
APPEAR, RESOLVE, PENDING_F, OPEN_F = (622, 706), (715, 800), 802, 812
MK_POP, MK_TURN, CLUSTER_M = 10, 8, 2.5
RUN_MIN, HEAD_TOL, EARLY_TOL = 2.0, 0.8, 3.0  # sprinkler check: runs >= 2 m, head within 0.8 m; the head
# circle starts when the tip touches its edge (up to ~1 frame before the tip reaches its centre)
Z_MK, RING_W, DOT_R = 8.444, 0.24, 0.2
MK_COL = {"RESOLVED": "#16a34a", "PENDING": "#f59e0b", "OPEN": "#e3262e"}
UI_COL = {"S93_UI_BG": "#161b21", "S93_UI_TEXT": "#ffffff", "S93_UI_TEXT2": "#c9d2da", "S93_UI_TEXT3": "#8d99a5",
          "S93_UI_RED": "#ff5a5f", "S93_UI_GREEN": "#3ddc84", "S93_UI_AMBER": "#fbbf24"}
PX0, PY0, PAD = s92.PANEL_X0, s92.PANEL_Y0, s92.PANEL_PAD
PANEL_IN, PANEL_OUT, NOTE_X = (620, 638), (841, 868), (PENDING_F, PENDING_F + 16)
# (id, issue, documented action kind, keyword of the issue title, short clash text, short action text)
CALLOUTS = [("BA-1", "S3-ISS-038", "hop", "rectangular duct", "PIPEWORK vs RECTANGULAR DUCT",
             "PIPE BUNDLES RAISED OVER THE DUCTS"),
            ("BA-2", "S3-ISS-039", "fcu_shift", "diffuser", "FCU vs 4-WAY CEILING DIFFUSER",
             "FCUs SHIFTED 0.35 m ALONG THEIR STRIP")]
CALL_OUT, CALL_CAP = (820, 838), (0.90, 0.68)

# ---- Part C ---------------------------------------------------------------------------------------------------------
FADES = OrderedDict([("S92_HUD_PANEL", (602, 620)), ("S92_HUD_COUNTER", (602, 620)),
                     ("DWG_ANNO_MAIN", (841, 880)), ("DWG_LEGEND", (846, 886)), ("DWG_DIMENSIONS", (846, 886)),
                     ("DWG_GRID", (852, 892)), ("DWG_SHEET", (848, 890)), (s92.SHEET_ADD, (848, 890)),
                     ("DWG_ARCH", (935, 990))] + [("DWG_" + n, (900, 950)) for n in s92.MEP])
MARKER_OUT, PAPER = (841, 870), (880, 935)
REVEAL_GROUPS = ("ARCH_SLABS", "ARCH_COLUMNS", "ARCH_CORES", "MEP_HVAC", "MEP_HYDRONIC", "MEP_PLUMBING", "MEP_FIRE",
                 "MEP_ELECTRICAL")
SKIP_COLL = ("SUPERSEDED", "ISSUE", "MARKER")
RISE = OrderedDict([("STRUCTURE", (("ARCH_COLUMNS", "ARCH_CORES"), 892, 945)), ("HVAC", (("MEP_HVAC",), 900, 962)),
                    ("HYDRONIC", (("MEP_HYDRONIC",), 908, 970)), ("PLUMBING", (("MEP_PLUMBING",), 916, 978)),
                    ("FIRE", (("MEP_FIRE",), 924, 986)), ("ELECTRICAL", (("MEP_ELECTRICAL",), 932, 994))])
Z_PIVOT, S0 = 8.38, 0.0005        # inside the L03 slab (8.15-8.40): collapsed geometry is hidden by slab and paper
BACKDROP = (0.80, 0.812, 0.83)    # camera-ray background (linear) - bright neutral grey, hidden behind the paper
MARKERS = [("S93_COORDINATION", F_B0), ("S93_RESOLVE", RESOLVE[0]), ("S93_TRANSITION", F_C0),
           ("S93_3D_HANDOVER", F_H), ("S93_END", F_C1), ("S94_START", F_C1 + 1)]

CTX, ORIG = {}, {}


def t_of(f):
    return (np.asarray(f, float) - 1.0) / FPS


def smoother(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * x * (x * (6 * x - 15) + 10)


# =============================================================================
# 1. CAMERA (C2 continuation of the 09.2 flight; pixel-matched perspective handover)
# =============================================================================
def quintic(t, t0, t1, p0, v0, a0, p1, v1, a1):
    """Quintic Hermite segment: value, velocity and acceleration given at both ends (C2 joins)."""
    T = t1 - t0
    s = np.clip((np.asarray(t, float) - t0) / T, 0.0, 1.0)
    s2, s3, s4, s5 = s * s, s ** 3, s ** 4, s ** 5
    h = [1 - 10 * s3 + 15 * s4 - 6 * s5, s - 6 * s3 + 8 * s4 - 3 * s5, 0.5 * s2 - 1.5 * s3 + 1.5 * s4 - 0.5 * s5,
         0.5 * s3 - s4 + 0.5 * s5, -4 * s3 + 7 * s4 - 3 * s5, 10 * s3 - 15 * s4 + 6 * s5]
    c = [np.asarray(x, float) for x in (p0, T * np.asarray(v0, float), T * T * np.asarray(a0, float),
                                       T * T * np.asarray(a1, float), T * np.asarray(v1, float), p1)]
    if c[0].ndim:
        h = [x[..., None] for x in h]
    return sum(hi * ci for hi, ci in zip(h, c, strict=True))


def piecewise(t, knots):
    t = np.asarray(t, float)
    out = np.empty(t.shape)
    out[t < knots[0][0]] = knots[0][1]
    out[t >= knots[-1][0]] = knots[-1][1]
    for (ta, pa, va, aa), (tb, pb, vb, ab) in zip(knots, knots[1:], strict=False):
        m = (t >= ta) & (t < tb)
        out[m] = quintic(t[m], ta, tb, pa, va, aa, pb, vb, ab)
    return out


def zoom_knots(full_o):
    lz = s92.pchip([z[0] for z in s92.CAM_ZOOM] + [s92.PULL_END],
                   [math.log(z[1]) for z in s92.CAM_ZOOM] + [math.log(full_o)])
    tz, h = s92.CAM_ZOOM[-1][0], 1e-3
    y0, y1, y2 = (float(lz(tz - k * h)) for k in (0, 1, 2))
    knots = [(tz, y0, (y0 - y1) / h, (y0 - 2 * y1 + y2) / (h * h)), (T_PEAK, math.log(full_o), 0.0, 0.0),
             (T_B, math.log(O_B_RATIO * full_o), DLOG_B, 0.0), (float(t_of(F_H)), math.log(O_H), DLOG_H, 0.0)]
    return lz, knots


def cam_uvo(frames, full_uv, full_o):
    """Per frame: sheet-uv centre and ortho width. Identical to 09.2 REV2 up to 7.1 s (zoom) / 7.7 s (centre)."""
    t = t_of(frames)
    ts = [p[0] for p in s92.CAM_PATH]
    fu = s92.clamped_spline(ts, [p[1][0] for p in s92.CAM_PATH])
    fv = s92.clamped_spline(ts, [p[1][1] for p in s92.CAM_PATH])
    lz, knots = zoom_knots(full_o)
    tz = knots[0][0]
    lo = np.where(t <= tz, lz(t), piecewise(t, knots))
    te = s92.CAM_PATH[-1][0]
    le = float(piecewise(np.array([te]), knots)[0])
    lf, lh = math.log(full_o), math.log(O_H)
    u, v = fu(t), fv(t)
    ue, ve = s92.CAM_PATH[-1][1]
    p = np.clip((lo - le) / (lf - le), 0.0, 1.0)
    g = p * p * (3 - 2 * p)                      # 09.2 pull-back: centre follows the zoom progress
    pull = (t > te) & (t <= T_PEAK)
    u = np.where(pull, ue + (full_uv[0] - ue) * g, u)
    v = np.where(pull, ve + (full_uv[1] - ve) * g, v)
    q = np.clip((lf - lo) / (lf - lh), 0.0, 1.0)
    gq = 2 * q - q * q                           # push-in: view stays inside the sheet, arrives at rest at bc
    bc = CTX["bc_uv"]
    after = t > T_PEAK
    u = np.where(after, full_uv[0] + (bc[0] - full_uv[0]) * gq, u)
    v = np.where(after, full_uv[1] + (bc[1] - full_uv[1]) * gq, v)
    return np.stack([u, v, np.exp(lo)], axis=1)


def camera_series_93(frames, full_uv, full_o):
    CTX["bc_uv"] = tuple(float(c) for c in s91.w2s(*CTX["bc_w"]))  # s91.CX/CY are set by s92.build by now
    return cam_uvo(frames, full_uv, full_o)


def persp_path(frames, bc_w, a0_w):
    """Target (world), distance, tilt from vertical, yaw for frames >= F_H (quintic per parameter)."""
    t = t_of(frames)
    t0, t1 = float(t_of(F_H)), float(t_of(F_C1))
    cam_e, tgt_e = np.array(R1_END[0]), np.array(R1_END[1])
    dv = tgt_e - cam_e
    d_e = float(np.linalg.norm(dv))
    tilt_e = math.atan2(math.hypot(dv[0], dv[1]), -dv[2])
    yaw_e = math.atan2(dv[1], dv[0])
    nxt = np.array(R2_NEXT[1]) - tgt_e
    v_t = nxt / np.linalg.norm(nxt) * END_V["target_m_s"]
    T0 = np.array([bc_w[0], bc_w[1], Z_PLANE])
    tgt = quintic(t, t0, t1, T0, np.zeros(3), a0_w, tgt_e, v_t, np.zeros(3))
    lD = quintic(t, t0, t1, math.log(O_H * LENS / SENSOR), DLOG_H, 0.0, math.log(d_e), END_V["log_dist_per_s"], 0.0)
    tilt = quintic(t, t0, t1, 0.0, 0.0, 0.0, tilt_e, math.radians(END_V["tilt_deg_s"]), 0.0)
    yaw = quintic(t, t0, t1, 0.0, 0.0, 0.0, yaw_e, math.radians(END_V["yaw_deg_s"]), 0.0)
    D = np.exp(lD)
    d = np.stack([np.sin(tilt) * np.cos(yaw), np.sin(tilt) * np.sin(yaw), -np.cos(tilt)], axis=1)
    loc = tgt - D[:, None] * d
    rot = np.stack([tilt, np.zeros_like(tilt), -math.pi / 2 + yaw], axis=1)
    return {"target": tgt, "dist": D, "tilt": tilt, "yaw": yaw, "loc": loc, "rot": rot,
            "end": {"camera": [round(x, 3) for x in cam_e], "look_at": [round(x, 3) for x in tgt_e],
                    "distance_m": round(d_e, 3), "tilt_deg": round(math.degrees(tilt_e), 2),
                    "yaw_deg": round(math.degrees(yaw_e), 2)}}


def key_ortho(cam, frames, cs):
    z = cam.location.z
    for k, f in enumerate(frames):
        u, v, o = cs[k]
        cam.location = (*s91.s2w(u, v), z)
        cam.keyframe_insert("location", frame=int(f))
        cam.data.ortho_scale = o
        cam.data.keyframe_insert("ortho_scale", frame=int(f))
    for fc in s92.fcurves(cam) + s92.fcurves(cam.data):
        s92.shape(fc, "BEZIER")


def make_persp(coll, frames, P):
    cd = bpy.data.cameras.new(CAM3D)
    cd.type, cd.lens, cd.sensor_width, cd.sensor_fit = "PERSP", LENS, SENSOR, "AUTO"
    cd.clip_start, cd.clip_end = 0.5, 1000.0
    cam = bpy.data.objects.new(CAM3D, cd)
    coll.objects.link(cam)
    for k, f in enumerate(frames):
        cam.location = tuple(P["loc"][k])
        cam.rotation_euler = tuple(P["rot"][k])
        cam.keyframe_insert("location", frame=int(f))
        cam.keyframe_insert("rotation_euler", frame=int(f))
    for fc in s92.fcurves(cam):
        s92.shape(fc, "BEZIER")
    return cam


# =============================================================================
# 2. PART A - JUNCTION-ACCURATE GRAPH, SPRINKLER CHECK, DETAIL TAGS, CONTRAST
# =============================================================================
def to_spines(g, pts):
    """Closest point on the spines of g to any of pts: (point on g, index in pts, distance)."""
    a, b = g["a"], g["b"]
    L = np.maximum(np.linalg.norm(b - a, axis=1), 1e-9)
    d = (b - a) / L[:, None]
    tt = np.clip(((pts[:, None, :] - a[None]) * d[None]).sum(axis=2), 0.0, L[None])
    q = a[None] + d[None] * tt[..., None]
    dist = np.linalg.norm(pts[:, None, :] - q, axis=2)
    i, j = np.unravel_index(int(np.argmin(dist)), dist.shape)
    return q[i, j], int(i), float(dist[i, j])


def junction(ga, gb):
    """(point on a, point on b, gap). A piece (head, fixture, fitting) on a run is reached where the run's centre
    line passes it; run-to-run and piece-to-piece junctions keep the 09.2 closest-vertex rule (approved timing)."""
    if not ga["blob"] and gb["blob"]:
        qa, i, _d = to_spines(ga, gb["V"])
        return qa, gb["V"][i], float(np.linalg.norm(qa - gb["V"][i]))
    return s92.closest_pair(ga["V"], gb["V"])


def elem_dist(g, p):
    if g["blob"]:
        return float(np.min(np.linalg.norm(g["V"] - p, axis=1)))
    return float(np.min(s92.seg_dist(p, g["a"], g["b"])[0]))


def _extend(x, k, fn):
    pad = np.pad(x, (k // 2, k // 2), mode="edge")
    return fn(np.lib.stride_tricks.sliding_window_view(pad, k), axis=1)


def label_tracks_93(fronts, cs, widths, panel_px):
    """09.2 label tracks plus a second separation pass: the 09.2 box-smoothed push can lag a sudden push by a few
    frames; here each push is held (max filter) before the same 15-frame smoothing, so it is never undercut."""
    final, alpha, view, _ov = ORIG["label_tracks"](fronts, cs, widths, panel_px)
    nd, nfr = alpha.shape
    H = s92.LBL_H
    for _pass in range(4):  # held offsets can reach a third label: repeat until nothing moves
        rect = final.copy()
        for fi in range(nfr):
            on = [di for di in range(nd) if alpha[di, fi] > 0]
            for _it in range(8):
                moved = False
                on.sort(key=lambda di: rect[di, fi, 1])
                for i in range(len(on)):
                    for j in range(i + 1, len(on)):
                        a, b = on[i], on[j]
                        (ax0, ay0), (bx0, by0) = rect[a, fi], rect[b, fi]
                        if ax0 < bx0 + widths[b] + 6 and bx0 < ax0 + widths[a] + 6 \
                                and ay0 < by0 + H + 4 and by0 < ay0 + H + 4:
                            push = ay0 + H + 4 - by0
                            if by0 + push + H <= s92.SAFE[3]:
                                rect[b, fi, 1] += push
                            else:
                                rect[a, fi, 1] -= push
                            moved = True
                if not moved:
                    break
        off = rect[:, :, 1] - final[:, :, 1]
        if not np.abs(off).max() > 0:
            break
        k = 15
        for di in range(nd):
            pos = _extend(_extend(np.maximum(off[di], 0), k, np.max), k, np.mean)
            neg = _extend(_extend(np.minimum(off[di], 0), k, np.min), k, np.mean)
            final[di, :, 1] += pos + neg
    ov = 0
    for fi in range(nfr):
        on = [di for di in range(nd) if alpha[di, fi] > 0.5]
        ov += sum(1 for i in range(len(on)) for j in range(i + 1, len(on))
                  if abs(final[on[i], fi, 1] - final[on[j], fi, 1]) < H
                  and final[on[i], fi, 0] < final[on[j], fi, 0] + widths[on[j]]
                  and final[on[j], fi, 0] < final[on[i], fi, 0] + widths[on[i]])
    CTX["label_overlap_frames_09_2_method"] = int(_ov)
    return final, alpha, view, ov


def network_graph_93(E, G, pm):
    """09.2 network graph with junctions on the run centre lines; terminals and fixtures attach to the nearest run
    (distance to its centre line, not to its centre); terminals are not attach targets."""
    by_layer = OrderedDict((n, [e["k"] for e in E if e["layer"] == n]) for n in s92.MEP)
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
        if n in s92.TREE_LAYERS:
            for k in ks:
                p, hops = E[k]["parent"], 0
                while p and p not in pos and hops < 40:
                    p, hops = pm.get(p), hops + 1
                if p in pos:
                    add(k, pos[p], "parent")
                elif n != "FCU":
                    roots.append(k)
        elif n not in s92.HOSTS:
            lo, hi = bb[:, :3] - s92.TOUCH, bb[:, 3:] + s92.TOUCH
            ov = np.all((lo[:, None, :] <= hi[None, :, :]) & (lo[None, :, :] <= hi[:, None, :]), axis=2)
            for a, b in zip(*np.nonzero(np.triu(ov, 1)), strict=True):
                add(ks[a], ks[b], "touch")
            d = bb[:, 3:] - bb[:, :3]
            roots += [ks[j] for j in range(len(ks)) if d[j, 2] > s91.RISER_MIN and max(d[j, 0], d[j, 1]) < 0.8]
    linked = {k for p in pairs for k in p}
    for n, ks in by_layer.items():
        net = [k for k in ks if k in linked and E[k]["cat"] not in s92.TERMINALS]
        if n in s92.HOSTS or not net:
            continue
        cn = np.array([G[k]["c"] for k in net])
        rad = np.array([float(np.max(np.linalg.norm(G[k]["V"] - G[k]["c"], axis=1))) for k in net])
        for k in ks:
            if k in linked or E[k]["cat"] not in s92.TERMINALS:
                continue
            c = G[k]["c"]
            near = np.nonzero(np.linalg.norm(cn - c, axis=1) <= s92.ATTACH + rad)[0]
            if not len(near):
                continue
            dd = [elem_dist(G[net[j]], c) for j in near]
            j = int(np.argmin(dd))
            if dd[j] <= s92.ATTACH:
                add(k, net[near[j]], "terminal")
    for n, hosts in s92.HOSTS.items():
        cand = [k for h in hosts for k in by_layer[h]]
        if cand:
            for k in by_layer[n]:
                add(k, min(cand, key=lambda h, k=k: elem_dist(G[h], G[k]["c"])), "host")
    adj = {e["k"]: [] for e in E}
    for a, b in sorted(pairs):
        ja, jb, gap = junction(G[a], G[b])
        adj[a].append((b, ja, jb, gap))
        jb2, ja2, gap2 = junction(G[b], G[a])
        adj[b].append((a, jb2, ja2, gap2))
    CTX["graph_kinds"] = kinds
    return adj, sorted(set(roots)), kinds


def sprinkler_timing(E, G, W):
    """Sprinkler head start frame vs the frame the drawn fire pipe under it (within 0.6 m) reaches it."""
    w = W["FIRE"]
    run_len = {e["k"]: float(np.linalg.norm(G[e["k"]]["b"] - G[e["k"]]["a"], axis=1).sum())
               for e in E if e["layer"] == "FIRE" and not G[e["k"]]["blob"]}
    sp = np.nonzero((w["mode"] == 0) & np.array([run_len.get(int(k), 0.0) >= RUN_MIN for k in w["k"]]))[0]
    A, d, t0, v = w["A"][sp], w["d"][sp], w["t0"][sp], w["v"][sp]
    pmin, pmax = np.maximum(w["pmin"][sp], 0.0), w["pmax"][sp]
    rows = []
    for e in E:
        if e["cat"] != "Sprinkler":
            continue
        g = G[e["k"]]
        appear = float(np.min(w["ta"][g["faces"]]))
        c = g["c"]
        s = ((c - A) * d).sum(axis=1)
        perp = np.linalg.norm(c - (A + d * s[:, None]), axis=1)
        ok = (s >= pmin - HEAD_TOL) & (s <= pmax + HEAD_TOL) & (perp <= HEAD_TOL)
        reach = float(np.min(t0[ok] + np.clip(s[ok], pmin[ok], pmax[ok]) / v[ok])) if ok.any() else None
        rows.append((appear, reach))
    rated = [(a, r) for a, r in rows if r is not None]
    early = np.array([r - a for a, r in rated if a < r - EARLY_TOL])
    lag = np.array([a - r for a, r in rated])
    return {"heads": len(rows), "heads_on_drawn_pipe": len(rated), "premature_heads": int(len(early)),
            "late_heads_over_1s": int((lag > FPS).sum()),
            "max_frames_before_pipe": round(float(early.max()), 1) if len(early) else 0.0,
            "head_after_pipe_frames": {"p10": round(float(np.percentile(lag, 10)), 1),
                                       "p50": round(float(np.percentile(lag, 50)), 1),
                                       "p90": round(float(np.percentile(lag, 90)), 1)} if len(lag) else None,
            "rule": f"premature = head starts more than {EARLY_TOL:.0f} frames before the drawn tip of a fire run (>= {RUN_MIN} m, "
                    f"spine faces of DWG_FIRE) within {HEAD_TOL} m reaches it; late = more than 1 s after"}


def extra_detail_layers():
    """Two more detail windows along the flight, made with the Stage 09.1 detail-tag functions (actual data)."""
    dd = json.loads(bpy.data.texts["HBC_DesignData.json"].as_string())
    plb = {}
    pf = os.path.join(HERE, "HBC_Stage4_Reports", "HBC_Plumbing_Elements.json")
    if os.path.isfile(pf):
        with open(pf, encoding="utf-8") as fh:
            plb = {r["id"]: r.get("path") for r in json.load(fh)["elements"] if r.get("path")}
    els, _cols = s91.scan(plb)
    drawn = {r["id"] for r in json.loads(bpy.data.texts[s91.TXT_I].as_string())["elements"]}
    for i, e in enumerate(els):
        if e["id"] in drawn:
            e["i"] = i
    A = s91.architecture(dd)
    wins = [{"center_uv": c, "box": (c[0] - s91.DETAIL_W / 2, c[1] - s91.DETAIL_H / 2, c[0] + s91.DETAIL_W / 2,
                                     c[1] + s91.DETAIL_H / 2)} for c in DETAIL_EXTRA]
    T1 = s91.Metrics()
    for w in wins:
        s91.tags_detail({"ANNO_DETAIL": s91.Layer("ANNO_DETAIL")}, T1, [dict(e) for e in els], A, w,
                        {"labels_detail": []})
    T2 = s91.Metrics(s91.measure(T1.req))
    out = []
    for w in wins:
        L, info = s91.Layer("ANNO_DETAIL"), {"labels_detail": []}
        s91.tags_detail({"ANNO_DETAIL": L}, T2, els, A, w, info)
        out.append((L, info["labels_detail"], w))
    return out, dd


def layers_object(name, parts, coll):
    """Merge 09.1 Layers into one mesh (materials DWG_<key>); per-face group id = (window, tag t)."""
    V, F, M, grp, keys = [], [], [], [], []
    for wi, (L, _lab, _w) in enumerate(parts):
        i0 = len(V)
        V += L.v
        for f, mi, t in zip(L.f, L.m, L.t, strict=True):
            key = L.keys[mi]
            if key not in keys:
                keys.append(key)
            F.append(tuple(i0 + x for x in f))
            M.append(keys.index(key))
            grp.append(wi * 1000.0 + round(t, 4))
    me = bpy.data.meshes.new(name)
    me.from_pydata(V, [], F)
    for k in keys:
        me.materials.append(bpy.data.materials.get("DWG_" + k) or bpy.data.materials["DWG_INK"])
    me.polygons.foreach_set("material_index", M)
    me.attributes.new("reveal_t", "FLOAT", "FACE").data.foreach_set("value", np.array(grp, np.float32))
    me.attributes.new("elem_idx", "INT", "FACE").data.foreach_set("value", np.full(len(F), -1, np.int32))
    me.update()
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    ob["HBC_DWG_LAYER"] = "ANNO_DETAIL"
    return ob


def tag_windows(ob, Lm, W):
    """Tags type in (left to right) TAG_DELAY frames after 80 % of the drawing around them is complete."""
    grp, = s92.face_arrays(ob, "reveal_t")
    cen_uv = s92.uv_of(Lm["cen"])
    pts = s92.uv_of(np.vstack([W[n]["c"] for n in s92.MEP]))
    te = np.concatenate([W[n]["te"] for n in s92.MEP])
    ta = np.zeros(len(grp))
    starts = []
    for gval in np.unique(grp):
        fs = np.nonzero(grp == gval)[0]
        lo, hi = cen_uv[fs].min(axis=0) - 1.5, cen_uv[fs].max(axis=0) + 1.5
        m = np.all((pts >= lo) & (pts <= hi), axis=1)
        if m.any():
            t_done = float(np.percentile(te[m], 80))
        else:
            t_done = float(te[np.argmin(np.linalg.norm(pts - (lo + hi) / 2, axis=1))])
        t_tag = min(t_done + TAG_DELAY, TAG_LAST)
        u = cen_uv[fs, 0]
        ta[fs] = t_tag + s92.ANNO_TYPE * (u - u.min()) / max(float(np.ptp(u)), 1e-6)
        starts.append(t_tag)
    return ta, starts


def grow_tags(ob, W, ng):
    Lm = s92.layer_mesh(ob)
    ta, starts = tag_windows(ob, Lm, W)
    nf = len(Lm["ls"])
    Wa = {"mode": np.ones(nf, int), "A": np.zeros((nf, 2)), "d": np.zeros((nf, 2)), "t0": np.zeros(nf),
          "v": np.zeros(nf), "ta": ta, "c": Lm["cen"], "proj": np.zeros(len(Lm["P"]))}
    s92.write_growth(ob, Lm, Wa, ng)
    return {"object": ob.name, "faces": nf, "tags": len(starts), "first_frame": round(min(starts), 1),
            "last_frame": round(max(starts) + s92.ANNO_TYPE + s92.POP, 1)}


def contrast_ramp():
    mats = set()
    for n in s92.MEP:
        mats |= {s.material.name for s in bpy.data.objects["DWG_" + n].material_slots if s.material}
    out = {}
    for nm in sorted(mats - NO_RAMP):
        m = bpy.data.materials[nm]
        em = next(n for n in m.node_tree.nodes if n.type == "EMISSION")
        c0 = tuple(em.inputs["Color"].default_value[:3])
        k = FILL_K if nm.endswith("_FILL") else LINE_K
        sock = em.inputs["Color"]
        sock.default_value = (*c0, 1.0)
        sock.keyframe_insert("default_value", frame=CONTRAST_RAMP[0])
        sock.default_value = (*(x * k for x in c0), 1.0)
        sock.keyframe_insert("default_value", frame=CONTRAST_RAMP[1])
        out[nm] = {"before": s91.lin_hex(c0), "after": s91.lin_hex(tuple(x * k for x in c0))}
    return out


# =============================================================================
# 3. FADES (object alpha via Object Info; the paper by its own keyed value)
# =============================================================================
def add_fade(m, paper=False):
    nt = m.node_tree
    out = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")
    lk = next(lk for lk in nt.links if lk.to_node == out and lk.to_socket.name == "Surface")
    src = lk.from_socket
    if src.node.type == "MIX_SHADER" and src.node.get("HBC_S93_FADE"):
        return None
    mix, tr = nt.nodes.new("ShaderNodeMixShader"), nt.nodes.new("ShaderNodeBsdfTransparent")
    mix["HBC_S93_FADE"] = True
    nt.links.new(tr.outputs[0], mix.inputs[1])
    nt.links.new(src, mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs["Surface"])
    if paper:
        val = nt.nodes.new("ShaderNodeValue")
        val.name = "HBC_S93_PAPER"
        val.outputs[0].default_value = 1.0
        nt.links.new(val.outputs[0], mix.inputs[0])
        return val
    oi = nt.nodes.new("ShaderNodeObjectInfo")
    nt.links.new(oi.outputs["Alpha"], mix.inputs[0])
    return None


def fade_material(name, hexc, from_object_colour=False):
    m = bpy.data.materials.new(name)
    c = s91.hex_lin(hexc)
    m.diffuse_color = (*c, 1.0)
    nt = s92.node_tree(m)
    em, tr = nt.nodes.new("ShaderNodeEmission"), nt.nodes.new("ShaderNodeBsdfTransparent")
    oi, mix = nt.nodes.new("ShaderNodeObjectInfo"), nt.nodes.new("ShaderNodeMixShader")
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    em.inputs["Color"].default_value = (*c, 1.0)
    if from_object_colour:
        nt.links.new(oi.outputs["Color"], em.inputs["Color"])
    nt.links.new(oi.outputs["Alpha"], mix.inputs[0])
    nt.links.new(tr.outputs[0], mix.inputs[1])
    nt.links.new(em.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs["Surface"])
    mix["HBC_S93_FADE"] = True
    m["HBC_S93"] = True
    m.surface_render_method = "BLENDED"   # smooth fades; dithered alpha shows noise on dark panels at 32 samples
    return m


def key_alpha(ob, frames_values, hide_after=None, show_from=None):
    """Bezier alpha keys (object colour alpha) and optional hide_render keys around them."""
    for f, a in frames_values:
        ob.color[3] = a
        ob.keyframe_insert("color", index=3, frame=f)
    if show_from is not None or hide_after is not None:
        if show_from is not None:
            ob.hide_render = True
            ob.keyframe_insert("hide_render", frame=show_from - 1)
        ob.hide_render = False
        ob.keyframe_insert("hide_render", frame=show_from if show_from is not None else 1)
        if hide_after is not None:
            ob.keyframe_insert("hide_render", frame=hide_after)
            ob.hide_render = True
            ob.keyframe_insert("hide_render", frame=hide_after + 1)
    for fc in s92.fcurves(ob):
        if fc.data_path == "color":
            s92.shape(fc, "BEZIER")
        elif fc.data_path == "hide_render":
            s92.shape(fc, "CONSTANT")


# =============================================================================
# 4. PART B - COORDINATION DATA, MARKERS, PANEL, CALLOUTS
# =============================================================================
def rev_n(r):
    return int(r[3:]) if r and r.startswith("REV") else 99


def coordination_data():
    with open(os.path.join(HERE, CORR), encoding="utf-8") as fh:
        D = json.load(fh)
    iss = {i["id"]: i for i in D["issues"]}
    acts = {a["id"]: a for a in D["actions"]}
    sel = [f for f in D["findings"] if f.get("level") == s91.LEVEL and f.get("rule") in CLASH_RULES]
    st = {"RESOLVED": "RESOLVED", "RESOLVED_PENDING_STRUCTURAL_APPROVAL": "PENDING", "UNRESOLVED": "OPEN"}
    unknown = sorted({f["status"] for f in sel} - set(st))
    if unknown:
        raise RuntimeError(f"unexpected finding status {unknown}")
    sel.sort(key=lambda f: f["detect_order"])
    cl = []
    for f in sel:
        s, p = st[f["status"]], np.array(f["point"][:2], float)
        for c in cl:
            if c["status"] == s and np.linalg.norm(np.mean(c["pts"], axis=0) - p) <= CLUSTER_M:
                c["pts"].append(p)
                c["f"].append(f)
                break
        else:
            cl.append({"status": s, "pts": [p], "f": [f]})
    for c in cl:
        P = np.array(c["pts"])
        c["c"] = P.mean(axis=0)
        c["r"] = float(min(2.6, max(1.3, float(np.max(np.linalg.norm(P - c["c"], axis=1))) + 0.7)))
        c["n"] = len(c["f"])
        c["d0"] = min(f["detect_order"] for f in c["f"])
        c["rev"] = max(rev_n(f.get("resolved_in")) for f in c["f"])
        c["issues"] = sorted({f["issue"] for f in c["f"]})
        c["z"] = round(float(np.mean([f["point"][2] for f in c["f"]])), 2)
    order = sorted(range(len(cl)), key=lambda i: cl[i]["d0"])
    span = APPEAR[1] - APPEAR[0] - MK_POP
    for r, i in enumerate(order):
        cl[i]["appear"] = int(round(APPEAR[0] + span * r / max(len(cl) - 1, 1)))
    res = sorted((c for c in cl if c["status"] == "RESOLVED"), key=lambda c: (c["rev"], c["d0"]))
    for r, c in enumerate(res):
        c["turn"] = int(round(RESOLVE[0] + (RESOLVE[1] - RESOLVE[0] - MK_TURN) * r / max(len(res) - 1, 1)))
    for r, c in enumerate(c for c in cl if c["status"] == "PENDING"):
        c["turn"] = PENDING_F + 3 * r
    for r, c in enumerate(c for c in cl if c["status"] == "OPEN"):
        c["turn"] = OPEN_F + 3 * r
    n = {k: sum(c["n"] for c in cl if c["status"] == k) for k in MK_COL}
    by_rule = {}
    for f in sel:
        by_rule.setdefault(f"{f['rule']} {f['status']}", 0)
        by_rule[f"{f['rule']} {f['status']}"] += 1
    open_issues = sorted({f["issue"] for f in sel if st[f["status"]] == "OPEN"})
    return {"findings": sel, "clusters": cl, "issues": iss, "actions": acts, "n": n, "by_rule_status": by_rule,
            "open_issues": open_issues, "total": len(sel)}


def ring_mesh(name, c):
    V, F = [], []
    r_o, r_i, n = c["r"], c["r"] - RING_W, 56
    for k in range(n):
        a = 2 * math.pi * k / n
        V += [(r_o * math.cos(a), r_o * math.sin(a), 0.0), (r_i * math.cos(a), r_i * math.sin(a), 0.0)]
    F += [(2 * k, 2 * ((k + 1) % n), 2 * ((k + 1) % n) + 1, 2 * k + 1) for k in range(n)]
    for p in {tuple(np.round(p - c["c"], 3)) for p in c["pts"]}:
        i0 = len(V)
        V += [(p[0] + DOT_R * math.cos(2 * math.pi * k / 12), p[1] + DOT_R * math.sin(2 * math.pi * k / 12), 0.001)
              for k in range(12)]
        F.append(tuple(range(i0, i0 + 12)))
    me = bpy.data.meshes.new(name)
    me.from_pydata(V, [], F)
    me.update()
    return me


def build_markers(coll, C, mat):
    obs = []
    red, green, amber = (s91.hex_lin(MK_COL[k]) for k in ("OPEN", "RESOLVED", "PENDING"))
    for i, c in enumerate(C["clusters"]):
        ob = bpy.data.objects.new(f"S93_ISSUE_{i:02d}", ring_mesh(f"S93_ISSUE_{i:02d}", c))
        coll.objects.link(ob)
        ob.data.materials.append(mat)
        ob.location = (float(c["c"][0]), float(c["c"][1]), Z_MK)
        ob["HBC_S93_issues"] = ", ".join(c["issues"])
        ob["HBC_S93_findings"] = c["n"]
        ob["HBC_S93_status"] = c["status"]
        a, t = c["appear"], c["turn"]
        final = {"RESOLVED": green, "PENDING": amber, "OPEN": red}[c["status"]]
        keys_c = [(a, (*red, 0.0)), (a + MK_POP, (*red, 1.0))]
        if c["status"] != "OPEN":
            keys_c += [(t, (*red, 1.0)), (t + MK_TURN, (*final, 1.0))]
        keys_c += [(MARKER_OUT[0], (*final, 1.0)), (MARKER_OUT[1], (*final, 0.0))]
        for f, col in keys_c:
            ob.color = col
            ob.keyframe_insert("color", frame=f)
        for f, s in [(a, 1.8), (a + MK_POP, 1.0), (t, 1.0), (t + 6, 1.22 if c["status"] == "RESOLVED" else 1.15),
                     (t + 14, 1.0)]:
            ob.scale = (s, s, 1.0)
            ob.keyframe_insert("scale", frame=f)
        key_alpha(ob, [], hide_after=MARKER_OUT[1], show_from=a)
        for fc in s92.fcurves(ob):
            if fc.data_path in ("color", "scale"):
                s92.shape(fc, "BEZIER")
        c["object"] = ob.name
        obs.append(ob)
    return obs


def counters(C, frames):
    ident, res = np.zeros(len(frames)), np.zeros(len(frames))
    f = np.asarray(frames, float)
    for c in C["clusters"]:
        ident += c["n"] * np.clip((f - c["appear"]) / MK_POP, 0.0, 1.0)
        if c["status"] == "RESOLVED":
            res += c["n"] * np.clip((f - c["turn"]) / MK_TURN, 0.0, 1.0)
    ident, res = np.round(ident).astype(int), np.round(res).astype(int)
    return ident, res, ident - res


def ui_parts_text(T, s, cap, x, y, key, z):
    return ("text", T, s, cap, x, y, key, z)


def build_panel(coll, hud, C, mats):
    title = "COORDINATION REVIEW  |  LEVEL 03"
    labs = ["ISSUES IDENTIFIED", "RESOLVED", "PENDING REVIEW"]
    note_a = "L03 CLASH / CLEARANCE FINDINGS  ·  STAGE 03 CORRECTION RECORDS"
    pend = sum(c["n"] for c in C["clusters"] if c["status"] == "PENDING")
    opn = sum(c["n"] for c in C["clusters"] if c["status"] == "OPEN")
    note_b = (f"PENDING: {pend} AWAIT STRUCTURAL APPROVAL  ·  {opn} OPEN ({', '.join(C['open_issues'])})")
    TB = s92.glyphs([title, "88"], s92.FONT_BOLD)
    TR = s92.glyphs(labs + [note_a, note_b], s92.FONT_REG)

    def lay(k):
        c1, cn, cl, c3 = 12.0 * k, 18.0 * k, 9.5 * k, 8.0 * k
        xs, x = [], PX0 + PAD
        for lab in labs:
            xs.append(x)
            x += s92.text_w(TB, "88", cn) + 6 * k + s92.text_w(TR, lab, cl) + 20 * k
        w = max(s92.text_w(TB, title, c1), x - 20 * k - PX0 - PAD, s92.text_w(TR, note_a, c3),
                s92.text_w(TR, note_b, c3))
        return c1, cn, cl, c3, xs, PX0 + 2 * PAD + w

    k = 1.0
    c1, cn, cl, c3, xs, x1 = lay(k)
    if x1 > s92.PANEL_MAX_X1:
        k = math.floor((s92.PANEL_MAX_X1 - PX0 - 2 * PAD) / (x1 - PX0 - 2 * PAD) * 100) / 100
        c1, cn, cl, c3, xs, x1 = lay(k)
    y_t = PY0 + PAD + c1
    y_n = y_t + 13 + cn
    y_x = y_n + 11 + c3
    y_b = y_x + PAD - 2
    w88 = s92.text_w(TB, "88", cn)
    lab_keys = ["S93_UI_TEXT2", "S93_UI_TEXT2", "S93_UI_TEXT2"]
    parts = [("quad", PX0, PY0, x1, y_b + 3, "S93_UI_BG", 0.010), ("quad", PX0, y_b, x1, y_b + 3, "S93_UI_RED", 0.011),
             ("text", TB, title, c1, PX0 + PAD, y_t, "S93_UI_TEXT", 0.012)]
    parts += [("text", TR, lab, cl, xs[i] + w88 + 6 * k, y_n, lab_keys[i], 0.012) for i, lab in enumerate(labs)]
    org = (RES[0] / 2, RES[1] / 2)
    obs = {}

    def mk(name, prts, keys):
        me = s92.px_mesh(name, prts, OrderedDict((kk, mats[kk]) for kk in keys), org)
        ob = bpy.data.objects.new(name, me)
        coll.objects.link(ob)
        ob.parent = hud
        obs[name] = ob
        return ob

    mk("S93_PANEL", parts, ["S93_UI_BG", "S93_UI_RED", "S93_UI_TEXT", "S93_UI_TEXT2"])
    mk("S93_PANEL_NOTE_A", [("text", TR, note_a, c3, PX0 + PAD, y_x, "S93_UI_TEXT3", 0.012)], ["S93_UI_TEXT3"])
    mk("S93_PANEL_NOTE_B", [("text", TR, note_b, c3, PX0 + PAD, y_x, "S93_UI_AMBER", 0.012)], ["S93_UI_AMBER"])
    f_bold = bpy.data.fonts.load(s92.FONT_BOLD, check_existing=True)
    ng, ids = s92.number_group(f_bold, "#")
    frames = np.arange(F_A1, F_C1 + 1)
    ident, res, pend_f = counters(C, frames)
    nums = []
    for i, (series, key) in enumerate(((ident, "S93_UI_TEXT"), (res, "S93_UI_GREEN"), (pend_f, "S93_UI_AMBER"))):
        ob = bpy.data.objects.new(f"S93_PANEL_NUM_{i}", bpy.data.meshes.new(f"S93_PANEL_NUM_{i}"))
        coll.objects.link(ob)
        ob.parent = hud
        ob.location = (s92.nx(xs[i]), s92.ny(y_n), 0.013)
        mod = ob.modifiers.new("HBC_S93_Number", "NODES")
        mod.node_group = ng
        s91.set_input(mod, ids["Size"], cn / TB["H"][5] / RES[0])
        s91.set_input(mod, ids["Material"], mats[key])
        nk = s92.key_series(ob, mod, ids["Value"], [(int(f), float(x)) for f, x in zip(frames, series, strict=True)])
        obs[ob.name] = ob
        nums.append(nk)
    for nm, ob in obs.items():
        a_in = NOTE_X if nm == "S93_PANEL_NOTE_B" else PANEL_IN
        a_out = NOTE_X if nm == "S93_PANEL_NOTE_A" else PANEL_OUT
        key_alpha(ob, [(a_in[0], 0.0), (a_in[1], 1.0), (a_out[0], 1.0), (a_out[1], 0.0)], hide_after=a_out[1],
                  show_from=a_in[0])
    return obs, {"rect_px": [PX0, PY0, round(x1, 1), round(y_b + 3, 1)], "scale": k,
                 "cap_px": {"title": round(c1, 1), "numbers": round(cn, 1), "labels": round(cl, 1),
                            "note": round(c3, 1)},
                 "lines": [title, " / ".join(labs), note_a, note_b], "number_keyframes": nums,
                 "final": {"identified": int(ident[-1]), "resolved": int(res[-1]), "pending_review": int(pend_f[-1])},
                 "monotonic": bool(np.all(np.diff(ident) >= 0) and np.all(np.diff(res) >= 0)),
                 "per_frame": {"frame": [int(f) for f in frames[::10]], "identified": [int(x) for x in ident[::10]],
                               "resolved": [int(x) for x in res[::10]], "pending": [int(x) for x in pend_f[::10]]}}


def sheet_mesh(name, parts, mats, z):
    V, F, M, keys = [], [], [], list(mats)

    def P(u, v, dz):
        x, y = s91.s2w(u, v)
        return (x, y, z + dz)

    for p in parts:
        i = len(V)
        if p[0] == "quad":
            _q, u0, v0, u1, v1, key, dz = p
            V += [P(u0, v0, dz), P(u1, v0, dz), P(u1, v1, dz), P(u0, v1, dz)]
            F.append((i, i + 1, i + 2, i + 3))
            M.append(keys.index(key))
        elif p[0] == "line":
            _l, a, b, w, key, dz = p
            V += [P(x, y, dz) for x, y in s91.seg_quad(a, b, w / 2, w / 2)]
            F.append((i, i + 1, i + 2, i + 3))
            M.append(keys.index(key))
        else:
            _t, T, s, cap, u, v, key, dz = p
            kk = cap / T["H"][5]
            V += [P(u + gx * kk, v + gy * kk, dz) for gx, gy in T[s][0]]
            for a, b, c in T[s][1]:
                F.append((i + a, i + b, i + c))
                M.append(keys.index(key))
    me = bpy.data.meshes.new(name)
    me.from_pydata(V, [], F)
    for m in mats.values():
        me.materials.append(m)
    me.polygons.foreach_set("material_index", M)
    me.update()
    return me


def build_callouts(coll, C, dd, mats):
    cy = s91.courtyards(dd)
    l1s, l2s = [], []
    for _b, iid, kind, kw, what, txt in CALLOUTS:
        fs = [f for f in C["findings"] if f["issue"] == iid]
        kinds = {C["actions"][a]["kind"] for f in fs for a in f["actions"]}
        revs = sorted({f["resolved_in"] for f in fs})
        if kinds != {kind} or any(f["status"] != "RESOLVED" for f in fs) or kw not in C["issues"][iid]["title"]:
            raise RuntimeError(f"{iid}: actions {kinds} / status / title differ from the documented case")
        l1s.append(f"{iid}  ·  RESOLVED {', '.join(revs)}")
        l2s.append((f"{len(fs)} CLASHES: {what}", txt))
    TB = s92.glyphs(l1s, s92.FONT_BOLD)
    TR = s92.glyphs([x for pair in l2s for x in pair], s92.FONT_REG)
    placed, out = [], []
    for (bid, iid, *_r), l1, l2 in zip(CALLOUTS, l1s, l2s, strict=True):
        cand = [c for c in C["clusters"] if iid in c["issues"]]
        c = max(cand, key=lambda c: sum(f["issue"] == iid for f in c["f"]))
        mu, mv = (float(x) for x in s91.w2s(*c["c"]))
        c1, c2 = CALL_CAP
        pad, strip = 0.55, 0.28
        w = max(s92.text_w(TB, l1, c1), *(s92.text_w(TR, s, c2) for s in l2)) + 2 * pad + strip
        h = 2 * pad + c1 + 2 * (0.45 + c2)
        box = min(cy.values(), key=lambda b: math.dist((mu, mv), (min(max(mu, b[0]), b[2]), min(max(mv, b[1]), b[3]))))
        u0 = min(max(mu - w / 2, box[0]), box[2] - w)
        v0 = min(max(mv - h / 2, box[1]), box[3] - h)
        for q in placed:
            if u0 < q[2] and q[0] < u0 + w and v0 < q[3] + 0.8 and q[1] < v0 + h + 0.8:
                v0 = q[3] + 0.8 if q[3] + 0.8 + h <= box[3] else q[1] - 0.8 - h
        u1, v1 = u0 + w, v0 + h
        placed.append((u0, v0, u1, v1))
        ex = (min(max(mu, u0), u1), min(max(mv, v0), v1))
        dirv = np.array(ex) - np.array([mu, mv])
        dn = float(np.linalg.norm(dirv))
        ring_pt = (mu + dirv[0] / dn * c["r"], mv + dirv[1] / dn * c["r"]) if dn > c["r"] else (mu, mv)
        parts = [("quad", u0, v0, u1, v1, "S93_UI_BG", 0.0), ("quad", u0, v0, u0 + strip, v1, "S93_UI_GREEN", 0.001),
                 ("text", TB, l1, c1, u0 + strip + pad, v1 - pad - c1, "S93_UI_GREEN", 0.002),
                 ("text", TR, l2[0], c2, u0 + strip + pad, v1 - pad - c1 - 0.45 - c2, "S93_UI_TEXT", 0.002),
                 ("text", TR, l2[1], c2, u0 + strip + pad, v1 - pad - c1 - 2 * (0.45 + c2), "S93_UI_TEXT2", 0.002)]
        if dn > c["r"]:
            parts.append(("line", ring_pt, ex, 0.14, "S93_MK_GREEN", -0.002))
        keys = ["S93_UI_BG", "S93_UI_GREEN", "S93_UI_TEXT", "S93_UI_TEXT2", "S93_MK_GREEN"]
        ob = bpy.data.objects.new(f"S93_CALLOUT_{bid}", sheet_mesh(f"S93_CALLOUT_{bid}", parts,
                                                                    OrderedDict((k, mats[k]) for k in keys),
                                                                    Z_MK + 0.004))
        coll.objects.link(ob)
        f_in = c["turn"] + MK_TURN + 2
        key_alpha(ob, [(f_in, 0.0), (f_in + 12, 1.0), (CALL_OUT[0], 1.0), (CALL_OUT[1], 0.0)],
                  hide_after=CALL_OUT[1], show_from=f_in)
        out.append({"id": bid, "issue": iid, "object": ob.name, "marker": c["object"], "lines": [l1, *l2],
                    "frames_visible": [f_in, CALL_OUT[1]], "box_uv": [round(x, 2) for x in (u0, v0, u1, v1)],
                    "marker_xy": [round(float(x), 3) for x in c["c"]]})
    return out


# =============================================================================
# 5. PART C - 3D REVEAL AND RISE
# =============================================================================
def l03_objects():
    out, skipped = OrderedDict((g, []) for g in REVEAL_GROUPS), 0
    hidden = OrderedDict()
    for ob in bpy.data.objects:
        if ob.get("HBC_VIS_LEVEL") != s91.LEVEL:
            continue
        g = ob.get("HBC_VIS_GROUP")
        if any(any(k in c.name.upper() for k in SKIP_COLL) for c in ob.users_collection):
            skipped += 1
            continue
        if g in out:
            out[g].append(ob)
        else:
            hidden[g] = hidden.get(g, 0) + 1
    return out, hidden, skipped


def reveal_3d(coll, groups):
    obs = [o for v in groups.values() for o in v]
    first = obs[0]
    first.hide_render = True
    first.keyframe_insert("hide_render", frame=F_REVEAL - 1)
    first.hide_render = False
    first.keyframe_insert("hide_render", frame=F_REVEAL)
    act, slot = first.animation_data.action, first.animation_data.action_slot
    act.name = "S93_L03_REVEAL"
    for fc in s92.fcurves(first):
        s92.shape(fc, "CONSTANT")
    for ob in obs[1:]:
        ad = ob.animation_data_create()
        ad.action = act
        with contextlib.suppress(AttributeError, TypeError):
            ad.action_slot = slot
    rigs = OrderedDict()
    inv = Matrix.Translation((0.0, 0.0, -Z_PIVOT))
    for name, (gs, f0, f1) in RISE.items():
        em = bpy.data.objects.new(f"S93_RISE_{name}", None)
        coll.objects.link(em)
        em.location = (0.0, 0.0, Z_PIVOT)
        em.keyframe_insert("scale", index=2, frame=F_REVEAL - 1)
        for f in range(F_REVEAL, f1 + 1):
            em.scale[2] = float(S0 + (1.0 - S0) * smoother((f - f0) / (f1 - f0))) if f >= f0 else S0
            em.keyframe_insert("scale", index=2, frame=f)
        em.scale[2] = 1.0
        em.keyframe_insert("scale", index=2, frame=f1 + 1)
        for fc in s92.fcurves(em):
            s92.shape(fc, "CONSTANT")
        n = 0
        for g in gs:
            for ob in groups[g]:
                ob.parent = em
                ob.matrix_parent_inverse = inv
                n += 1
        rigs[name] = {"empty": em.name, "groups": list(gs), "objects": n, "frames": [f0, f1]}
    return rigs


# =============================================================================
# 6. CHECKS
# =============================================================================
def project(sc, cam, pts, f):
    sc.frame_set(f)
    return np.array([[(c := world_to_camera_view(sc, cam, Vector(p))).x * RES[0], (1 - c.y) * RES[1]] for p in pts])


def handover_checks(sc, ortho, persp, bc_w):
    xs = np.linspace(bc_w[0] - 28, bc_w[0] + 28, 7)
    ys = np.linspace(bc_w[1] - 32, bc_w[1] + 32, 7)
    pts = [(x, y, z) for x in xs for y in ys for z in (8.406, Z_PLANE, 8.444)]
    po, pp = project(sc, ortho, pts, F_H), project(sc, persp, pts, F_H)
    seq = []
    for f in range(F_H - 3, F_H + 4):
        cam = ortho if f < F_H else persp
        seq.append(project(sc, cam, pts[1::3], f))
    disp = [round(float(np.mean(np.linalg.norm(seq[i + 1] - seq[i], axis=1))), 3) for i in range(len(seq) - 1)]
    return {"frame": F_H, "max_px_difference_ortho_vs_perspective": round(float(np.max(np.linalg.norm(po - pp,
                                                                                                     axis=1))), 3),
            "mean_px_displacement_per_frame_f872_to_f878": disp,
            "points": len(pts), "plane_z": [8.406, Z_PLANE, 8.444]}


def motion_metrics(cs, P, frames_o, frames_p):
    """Apparent centre speed (frame widths / s), zoom rate (log / s) and their changes across frames 1-1020."""
    cw = np.array([s91.s2w(u, v) for u, v, _o in cs])
    width = np.concatenate([cs[:, 2], P["dist"] * SENSOR / LENS])
    cen = np.vstack([cw, P["target"][:, :2]])
    fr = np.concatenate([frames_o, frames_p])
    sp = np.linalg.norm(np.diff(cen, axis=0), axis=1) / width[1:] * FPS
    zr = np.diff(np.log(width)) * FPS
    acc_s, acc_z = np.abs(np.diff(sp)) * FPS, np.abs(np.diff(zr)) * FPS
    rot = np.degrees(np.abs(np.diff(P["tilt"]))) * FPS

    def around(a, f, k=3):
        i = int(np.nonzero(fr[1:] == f)[0][0])
        return [round(float(x), 4) for x in a[max(0, i - k): i + k + 1]]

    return {"max_centre_speed_frame_widths_s": round(float(sp.max()), 3),
            "max_zoom_rate_log_s": round(float(np.abs(zr).max()), 3),
            "max_centre_accel_frame_widths_s2": round(float(acc_s.max()), 3),
            "max_zoom_accel_log_s2": round(float(acc_z.max()), 3),
            "max_tilt_rate_deg_s": round(float(rot.max()), 2),
            "around_f600": {"speed": around(sp, 600), "zoom": around(zr, 600)},
            "around_f841": {"speed": around(sp, 841), "zoom": around(zr, 841)},
            "around_handover": {"speed": around(sp, F_H), "zoom": around(zr, F_H)},
            "frames_at_rest": int(((sp < 0.002) & (np.abs(zr) < 0.002)).sum())}


def paper_cover(P, frames_p, fr_uv):
    """Perspective frames while the paper is still visible: do the view corners stay on the paper?"""
    pu0, pv0, pu1, pv1 = fr_uv[0] - 20, fr_uv[1] - 20, fr_uv[2] + 20, fr_uv[3] + 20
    hx, hy = SENSOR / LENS / 2, SENSOR / LENS / 2 * RES[1] / RES[0]
    bad = 0
    for k, f in enumerate(frames_p):
        if f > PAPER[1]:
            break
        R = Matrix.Rotation(P["rot"][k][2], 3, "Z") @ Matrix.Rotation(P["rot"][k][0], 3, "X")
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            d = R @ Vector((sx * hx, sy * hy, -1.0))
            if d.z >= -1e-6:
                bad += 1
                continue
            s = (8.406 - P["loc"][k][2]) / d.z
            x, y = P["loc"][k][0] + d.x * s, P["loc"][k][1] + d.y * s
            u, v = s91.w2s(x, y)
            bad += not (pu0 <= u <= pu1 and pv0 <= v <= pv1)
    return bad


# =============================================================================
# 7. BUILD
# =============================================================================
def build(a, fix=True):
    t0 = time.time()
    src = bpy.data.filepath
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or HERE, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    if bpy.data.objects.get(CAM3D) or bpy.data.collections.get(COLL):
        raise RuntimeError("Stage 09.3 already present; open the Stage 09.1 file.")
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    slabs = [o for o in bpy.data.objects if o.get("HBC_VIS_LEVEL") == s91.LEVEL and o.get("HBC_VIS_GROUP") ==
             "ARCH_SLABS"]
    bb = np.array([s91.bbw(o) for o in slabs])
    bc_w = ((bb[:, 0].min() + bb[:, 3].max()) / 2, (bb[:, 1].min() + bb[:, 4].max()) / 2)
    basis_before = {o.name: [round(x, 6) for r in o.matrix_basis for x in r]
                    for o in bpy.data.objects if o.get("HBC_VIS_LEVEL") == s91.LEVEL}
    # ---- 09.2 opening, rebuilt with the 09.3 patches ------------------------------------------------------------
    CTX["bc_w"] = bc_w
    s92.camera_series = camera_series_93
    s92.MARKERS = [(n, f) for n, f in s92.MARKERS if n != "S92_HOLD"] + [("S92_FULL_SHEET", int(T_PEAK * FPS) + 1)]
    if fix:
        s92.network_graph = network_graph_93
    orig_plan = s92.plan_growth

    def plan_wrap(E, G, Lms, adj, roots, cs):
        r = orig_plan(E, G, Lms, adj, roots, cs)
        CTX.update(E=E, G=G, Lms=Lms, W=r[4])
        return r

    s92.plan_growth = plan_wrap
    if fix:
        ORIG["label_tracks"] = s92.label_tracks
        s92.label_tracks = label_tracks_93
    tmp = tempfile.mkdtemp(prefix="hbc_s93_")
    s92.build({"out": out, "reports": tmp, "save": False})
    with open(os.path.join(tmp, s92.TXT_J), encoding="utf-8") as fh:
        J92 = json.load(fh)
    shutil.rmtree(tmp, ignore_errors=True)
    E, G, W = CTX["E"], CTX["G"], CTX["W"]
    spr = sprinkler_timing(E, G, W)
    print(f"Stage 09.3: opening rebuilt ({time.time() - t0:.1f} s), fix={fix}, sprinklers {spr}")
    if not fix:
        os.makedirs(rep_dir, exist_ok=True)
        with open(os.path.join(rep_dir, BASELINE_J), "w", encoding="utf-8") as fh:
            json.dump({"note": "09.2 REV2 network graph (corner-vertex junctions), same camera as 09.3",
                       "sprinklers": spr, "graph_edges": J92["growth"]["graph_edges"],
                       "mep_finish_frame": J92["checks"]["mep_finish_frame"]}, fh, indent=1)
        return
    sc = bpy.context.scene
    txt92 = bpy.data.texts.get(s92.TXT_J)
    if txt92:
        txt92.name = "HBC_S93_OpeningBuild_9_2.json"
    root = bpy.data.collections[s91.ROOT]
    coll = bpy.data.collections.new(COLL)
    root.children.link(coll)
    with open(os.path.join(HERE, s91.REPORT_DIR, s91.TXT_J), encoding="utf-8") as fh:
        J91 = json.load(fh)
    ng = bpy.data.node_groups["HBC_S92_Grow"]

    # ---- Part A: detail tags, contrast ---------------------------------------------------------------------------
    det = bpy.data.objects["DWG_ANNO_DETAIL"]
    det.hide_render = False
    tags = [grow_tags(det, W, ng)]
    extra, dd = extra_detail_layers()
    det2 = layers_object("DWG_S93_ANNO_DETAIL", extra, coll)
    tags.append(grow_tags(det2, W, ng))
    tags[-1]["windows_uv"] = [list(w["center_uv"]) for _L, _l, w in extra]
    tags[-1]["labels"] = [x["text"] for _L, lab, _w in extra for x in lab]
    contrast = contrast_ramp()
    print(f"Stage 09.3: Part A ({time.time() - t0:.1f} s): tags {tags}")

    # ---- fades on the drawing and HUD materials ---------------------------------------------------------------------
    paper_val = None
    for m in list(bpy.data.materials):
        if m.name == "DWG_PAPER":
            paper_val = add_fade(m, paper=True)
        elif (m.name.startswith("DWG_") or m.name.startswith("S92_")) and not m.name.startswith("S92_LBL") \
                and m.node_tree is not None:
            add_fade(m)
    paper_val.outputs[0].default_value = 1.0
    paper_val.outputs[0].keyframe_insert("default_value", frame=PAPER[0])
    paper_val.outputs[0].default_value = 0.0
    paper_val.outputs[0].keyframe_insert("default_value", frame=PAPER[1])
    fades = dict(FADES)
    fades[det.name] = fades[det2.name] = DETAIL_FADE
    for nm, (f0, f1) in fades.items():
        ob = bpy.data.objects[nm]
        hide = PAPER[1] if nm == "DWG_SHEET" else f1
        key_alpha(ob, [(f0, 1.0), (f1, 0.0)], hide_after=hide)
    lab_fix = []
    for ob in bpy.data.objects:
        if ob.name.startswith("S92_LABEL_"):
            fc = s92.fcurve(ob, '["alpha"]')
            a600 = fc.evaluate(F_A1)
            if a600 > 0:
                ob["alpha"] = a600
                ob.keyframe_insert('["alpha"]', frame=F_A1)
                ob["alpha"] = 0.0
                ob.keyframe_insert('["alpha"]', frame=F_A1 + 20)
                lab_fix.append(ob.name)
            ob.hide_render = False
            ob.keyframe_insert("hide_render", frame=F_A1 + 21)
            ob.hide_render = True
            ob.keyframe_insert("hide_render", frame=F_A1 + 22)
            for f2 in s92.fcurves(ob):
                if f2.data_path == "hide_render":
                    s92.shape(f2, "CONSTANT")

    # ---- Part B ------------------------------------------------------------------------------------------------------
    C = coordination_data()
    mats = OrderedDict((k, fade_material(k, h)) for k, h in UI_COL.items())
    mats["S93_MK_GREEN"] = fade_material("S93_MK_GREEN", MK_COL["RESOLVED"])
    mk_mat = fade_material("S93_ISSUE_MARKER", MK_COL["OPEN"], from_object_colour=True)
    markers = build_markers(coll, C, mk_mat)
    hud = bpy.data.objects[s92.HUD]
    for ob in hud.children_recursive:        # 09.2 HUD fades out: blended, not dithered (slot order = draw order)
        for sl in ob.material_slots:
            if sl.material is not None:
                sl.material.surface_render_method = "BLENDED"
    panel_obs, panel = build_panel(coll, hud, C, mats)
    callouts = build_callouts(coll, C, dd, mats)
    print(f"Stage 09.3: Part B ({time.time() - t0:.1f} s): {len(markers)} markers, counts {C['n']}, panel {panel['final']}")

    # ---- camera: orthographic continuation and perspective handover -------------------------------------------------
    full = bpy.data.objects[s91.CAM_FULL]
    full_uv = tuple(float(c) for c in s91.w2s(*p5.world_matrix(full).translation[:2]))
    full_o = full.data.ortho_scale
    ortho = bpy.data.objects[s92.CAM]
    fo = np.arange(s92.F_START, F_H)
    cs_all = cam_uvo(np.arange(s92.F_START, F_H + 3), full_uv, full_o)
    key_ortho(ortho, np.arange(F_A1 + 1, F_H + 3), cs_all[F_A1:])
    cs = cs_all[: len(fo)]
    h = 1.0 / FPS
    cw = np.array([s91.s2w(u, v) for u, v, _o in cs_all[F_H - 3: F_H]])
    a0_w = np.array([*((cw[2] - 2 * cw[1] + cw[0]) / (h * h)), 0.0])  # ortho centre acceleration at the handover
    fp = np.arange(F_H, F_C1 + 1)
    P = persp_path(fp, bc_w, a0_w)
    persp = make_persp(coll, fp, P)
    for nm, f in MARKERS:
        sc.timeline_markers.new(nm, frame=f)
    for mk in sc.timeline_markers:
        if mk.name == "S92_START":
            mk.camera = ortho
        elif mk.name == "S93_3D_HANDOVER":
            mk.camera = persp
    sc.camera = ortho

    # ---- Part C: 3D reveal, rise, backdrop -------------------------------------------------------------------------
    groups, hidden, skipped = l03_objects()
    rigs = reveal_3d(coll, groups)
    world = sc.world
    bd = world.node_tree.nodes.get("HBC_CameraBackdrop")
    bd_before = tuple(round(x, 4) for x in bd.inputs["Color"].default_value[:3])
    bd.inputs["Color"].default_value = (*BACKDROP, 1.0)
    zr = {}
    for g, obs in groups.items():
        z = np.array([[s91.bbw(o)[2], s91.bbw(o)[5]] for o in obs])
        zr[g] = [round(float(z[:, 0].min()), 3), round(float(z[:, 1].max()), 3)]
    paper_z = s91.Z0 + s91.DZ_PAPER
    collapsed_top = {g: round(Z_PIVOT + (zr[g][1] - Z_PIVOT) * S0, 4) for g in zr if g != "ARCH_SLABS"}
    print(f"Stage 09.3: Part C ({time.time() - t0:.1f} s): reveal {[len(v) for v in groups.values()]}, rigs "
          f"{[r['objects'] for r in rigs.values()]}")

    # ---- checks ------------------------------------------------------------------------------------------------------
    fr = J91["sheet"]["frame_uv"]
    u, v, o = cs[:, 0], cs[:, 1], cs[:, 2]
    hw, hh = o / 2, o * RES[1] / RES[0] / 2
    tol = o / RES[0]                                   # one pixel
    inside = (u - hw >= fr[0] - tol) & (u + hw <= fr[2] + tol) & (v - hh >= fr[1] - tol) & (v + hh <= fr[3] + tol)
    mot = motion_metrics(cs, P, fo, fp)
    hov = handover_checks(sc, ortho, persp, bc_w)
    sc.frame_set(1)
    basis_after = {n: [round(x, 6) for r in bpy.data.objects[n].matrix_basis for x in r] for n in basis_before}
    w1 = [p5.world_matrix(bpy.data.objects[n]) for n in list(basis_before)[:: max(1, len(basis_before) // 200)]]
    world_ok_f1 = all(np.allclose(np.array(m), np.array(bpy.data.objects[n].matrix_basis), atol=1e-6)
                      for m, n in zip(w1, list(basis_before)[:: max(1, len(basis_before) // 200)], strict=True))
    sc.frame_set(F_C1)
    rig_scale_end = {r["empty"]: round(bpy.data.objects[r["empty"]].matrix_world.to_scale().z, 6)
                     for r in rigs.values()}
    sc.frame_set(1)
    baseline = None
    bpath = os.path.join(rep_dir, BASELINE_J)
    if os.path.isfile(bpath):
        with open(bpath, encoding="utf-8") as fh:
            baseline = json.load(fh)
    n_tot = C["total"]
    in_bld = all(0 <= c["c"][0] <= 59.6 and 0 <= c["c"][1] <= 68.0 for c in C["clusters"])
    K = OrderedDict([
        ("sprinklers_after_fix", spr),
        ("sprinklers_before_fix", baseline["sprinklers"] if baseline else None),
        ("opening_counter_recount_ok", J92["checks"]["counter_recount_ok"]),
        ("opening_all_elements_drawn_by_frame", J92["checks"]["all_elements_drawn_by_frame"]),
        ("opening_mep_finish_frame", J92["checks"]["mep_finish_frame"]),
        ("opening_frames_without_drawing_in_view_1_to_8s", J92["checks"]["frames_without_drawing_in_view_1_to_8s"]),
        ("opening_label_overlap_frames", J92["checks"]["label_overlap_frames"]),
        ("labels_faded_after_600", lab_fix),
        ("ortho_view_inside_sheet_within_1px_frames_1_to_handover", bool(inside.all())),
        ("ortho_view_outside_sheet", {"frames": [int(f) for f in np.nonzero(~inside)[0][[0, -1]] + 1]
                                      if (~inside).any() else [], "count": int((~inside).sum()),
                                      "max_overshoot_px": round(float(max(0.0, *(np.maximum.reduce([
                                          fr[0] - (u - hw), (u + hw) - fr[2], fr[1] - (v - hh), (v + hh) - fr[3]])
                                          * RES[0] / o))), 2)}),
        ("opening_label_overlap_frames_09_2_method", CTX.get("label_overlap_frames_09_2_method")),
        ("perspective_view_corners_off_paper_while_paper_visible", paper_cover(P, fp, fr)),
        ("camera_motion", mot), ("handover", hov),
        ("coordination_counts", {"findings": n_tot, **C["n"], "markers": len(C["clusters"]),
                                 "markers_by_status": {k: sum(c["status"] == k for c in C["clusters"]) for k in MK_COL},
                                 "by_rule_status": C["by_rule_status"]}),
        ("counters_final_match_records", panel["final"] == {"identified": n_tot, "resolved": C["n"]["RESOLVED"],
                                                            "pending_review": C["n"]["PENDING"] + C["n"]["OPEN"]}),
        ("counters_monotonic", panel["monotonic"]),
        ("markers_inside_building_footprint", in_bld),
        ("markers_level", s91.LEVEL),
        ("collapsed_geometry_top_below_paper", {"paper_z": round(paper_z, 4), "top_z": collapsed_top,
                                                "ok": all(z < paper_z for z in collapsed_top.values())}),
        ("rise_scale_at_frame_1020", rig_scale_end),
        ("model_matrix_basis_unchanged", basis_before == basis_after),
        ("model_world_matrix_at_frame_1_equals_basis", world_ok_f1),
        ("l03_objects_revealed", {g: len(v) for g, v in groups.items()}),
        ("l03_objects_kept_hidden", hidden), ("l03_objects_skipped_superseded_or_markers", skipped)])
    print(f"Stage 09.3: checks ({time.time() - t0:.1f} s): inside {K['ortho_view_inside_sheet_within_1px_frames_1_to_handover']},"
          f" paper {K['perspective_view_corners_off_paper_while_paper_visible']}, handover {hov}, motion {mot}, "
          f"counters {K['counters_final_match_records']}")

    # ---- report ------------------------------------------------------------------------------------------------------
    fa_w, fb_w = (int(T_PEAK * FPS) + 1), F_C0
    samples = [1, 300, 463, fa_w, 700, fb_w, F_H - 1]
    lz_knots = zoom_knots(full_o)[1]
    J = OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"),
        ("stage", "09.3 BIM coordination review and 2D-to-3D transition (L03)"),
        ("disclaimer", DISCLAIMER), ("generated", time.strftime("%Y-%m-%d %H:%M:%S")),
        ("input", {"file": os.path.basename(src), "md5": p4.file_md5(src) if src and os.path.isfile(src) else None,
                   "opened_read_only": True}),
        ("output", os.path.basename(out)),
        ("baseline", "Stage 09.2 REV2 (commit edd3b95) is rebuilt from the Stage 09.1 file with the 09.3 patches; "
                     "the REV2 .blend and preview files are not touched"),
        ("reference", {"file": s92.REFERENCE, "segment_analysed_s": [9, 17],
                       "used_for": ["red issue circles across the full sheet turning green", "dark issue status box",
                                    "circles and sheet fade, plan turns into a 3D floor plate, slow zoom then tilt",
                                    "systems rise to their real height"],
                       "not_reproduced": ["AI-agent wording ('coordinator agent')", "'0 open issues' (not true for "
                                          "this model)", "monitor, room and recording artefacts"]}),
        ("timeline", OrderedDict([
            ("fps", FPS), ("frames", [1, F_C1]), ("seconds", F_C1 / FPS), ("project_frames", [1, PROJECT_END]),
            ("time_of_frame", "t = (frame - 1) / 60 s"),
            ("segments", {"drawing_09_2": [1, F_A1], "coordination_review": [F_B0, F_B1],
                          "transition_2d_3d": [F_C0, F_C1], "next_stage_09_4_starts": F_C1 + 1}),
            ("markers", {m.name: m.frame for m in sorted(sc.timeline_markers, key=lambda m: m.frame)}),
            ("camera_bindings", {"S92_START (frame 1)": s92.CAM, f"S93_3D_HANDOVER (frame {F_H})": CAM3D})])),
        ("part_a", OrderedDict([
            ("sprinkler_fix", {"cause": "09.2 joined elements at their closest corner vertices; a long pipe has "
                                        "corners only at its ends, so heads in the middle of a pipe started when the "
                                        "pipe started",
                               "fix": "a piece on a run (head, fixture, fitting) is reached where the run's centre "
                                      "line passes it; terminals attach to the nearest run by centre-line distance, "
                                      "never to another terminal; run-to-run junctions unchanged",
                               "before": baseline["sprinklers"] if baseline else None, "after": spr,
                               "graph_edges_before": baseline["graph_edges"] if baseline else None,
                               "graph_edges_after": CTX.get("graph_kinds")}),
            ("detail_annotations", tags),
            ("contrast_ramp", {"frames": list(CONTRAST_RAMP), "line_factor_linear": LINE_K,
                               "fill_factor_linear": FILL_K, "materials": contrast}),
            ("camera", "identical to REV2 until 7.1 s; the pull-back then comes to rest on the full sheet at "
                       f"{T_PEAK} s (quintic, zero speed and acceleration) and continues as a slow push-in; the "
                       "REV2 hold (9.3-10 s) is replaced"),
            ("opening_growth", {"finish": J92["growth"]["layers"], "speeds_note": "speeds may be raised by the 09.2 "
                                "deadline rule"})])),
        ("part_b", OrderedDict([
            ("source", f"{CORR} (Stage 03 - 03.3 correction records), level {s91.LEVEL}, rules {list(CLASH_RULES)}"),
            ("definition", "findings = clash / clearance pairs (H3) and coinciding support pairs (H11) of L03; "
                           "other L03 findings (support load path, spacing, velocity) are engineering remarks, not "
                           "clashes, and are not shown"),
            ("counts", {"issues_identified": n_tot, "resolved": C["n"]["RESOLVED"],
                        "pending_review": C["n"]["PENDING"] + C["n"]["OPEN"],
                        "pending_structural_approval": C["n"]["PENDING"], "open": C["n"]["OPEN"],
                        "open_issue_ids": C["open_issues"]}),
            ("timing", {"appear": list(APPEAR), "resolve": list(RESOLVE), "pending_amber": PENDING_F,
                        "open_pulse": OPEN_F, "fade_out": list(MARKER_OUT)}),
            ("markers", [{"object": c["object"], "status": c["status"], "findings": c["n"], "issues": c["issues"],
                          "xy": [round(float(x), 3) for x in c["c"]], "finding_z_mean": c["z"],
                          "radius_m": round(c["r"], 2), "appear": c["appear"], "turn": c["turn"]}
                         for c in C["clusters"]]),
            ("panel", panel), ("callouts", callouts),
            ("excluded", [{"id": "BA-3 / S33-A029", "reason": "roof support (level RF), not on L03; not projected "
                                                               "onto the L03 plan"}])])),
        ("part_c", OrderedDict([
            ("fades", {k: list(v) for k, v in fades.items()} | {"S93 panel": list(PANEL_OUT),
                                                               "S93 markers": list(MARKER_OUT),
                                                               "S93 callouts": list(CALL_OUT),
                                                               "paper (DWG_PAPER value)": list(PAPER)}),
            ("handover", {"frame": F_H, "method": "only plan-level content (z 8.406-8.444) is visible at the "
                          "handover; the perspective camera looks straight down at the same centre from "
                          f"{O_H * LENS / SENSOR:.2f} m ({LENS:.0f} mm, sensor {SENSOR:.0f} mm), so its frame width "
                          f"at z {Z_PLANE} equals the ortho width {O_H} m; the log-distance rate equals the ortho "
                          "zoom rate and the target continues the ortho centre (position, velocity, acceleration)"}),
            ("perspective_path", {"frames": [F_H, F_C1], "end": P["end"], "end_velocity": END_V,
                                  "route": "Stage 07 route R1 end = R2 start (checked clear in Stage 07)",
                                  "next_waypoint_R2": {"camera": list(R2_NEXT[0]), "look_at": list(R2_NEXT[1])}}),
            ("reveal", {"frame": F_REVEAL, "groups": list(REVEAL_GROUPS), "objects": {g: len(v) for g, v in
                                                                                       groups.items()},
                        "kept_hidden": hidden, "z_range": zr,
                        "method": "one shared action keys hide_render (hidden to frame 860); geometry is collapsed "
                                  "into the slab by its rise parent until it rises"}),
            ("rise", {"pivot_z": Z_PIVOT, "collapsed_scale": S0, "rigs": rigs,
                      "note": "rise parents S93_RISE_* have scale 1 at frames <= 860 and >= their end frame; world "
                              "matrices of the L03 objects equal their matrix_basis there"}),
            ("backdrop", {"node": "HBC_CameraBackdrop", "before_linear": bd_before,
                          "after_linear": list(BACKDROP), "visible_from": "paper fade (frame 880)"})])),
        ("camera", {"ortho": s92.CAM, "perspective": CAM3D, "zoom_knots_s_log": [[round(x, 5) for x in k]
                                                                                 for k in lz_knots],
                    "samples": [{"frame": int(f), "center_uv": [round(float(cs[f - 1, 0]), 3),
                                                                 round(float(cs[f - 1, 1]), 3)],
                                 "ortho": round(float(cs[f - 1, 2]), 3)} for f in samples],
                    "building_centre_xy": [round(x, 3) for x in bc_w],
                    "end_state_frame_1020": {"location": [round(float(x), 3) for x in P["loc"][-1]],
                                             "rotation_euler_deg": [round(math.degrees(float(x)), 3)
                                                                    for x in P["rot"][-1]],
                                             "lens_mm": LENS, "target": [round(float(x), 3) for x in P["target"][-1]],
                                             "velocity_per_s": END_V}}),
        ("checks", K),
        ("model_preserved", {"engineering_geometry": "unchanged (no mesh edits); L03 objects parented to rise "
                                                     "empties, matrix_basis unchanged",
                             "stage8_statistics": "unchanged (L03 counters 84 / 64 / 20 are Stage 03 record counts)",
                             "new_objects": sorted(o.name for o in coll.all_objects)}),
        ("known_limitations", [
            "Coordination markers replay documented Stage 03 records; no new clash detection was run.",
            "Callouts show the documented resolution; the superseded pre-correction geometry is not animated.",
            "The 2D-to-3D transition reveals L03 only (slab, columns, cores, MEP); beams, facade and other levels "
            "stay hidden until later stages.",
            "Rising MEP is scaled vertically about the slab during the rise (frames 892-994); final geometry is the "
            "modelled geometry.",
            "Panel and callout text use the Windows Arial font files (external reference).",
            "Opening labels: the extra separation pass cuts touching discipline labels from 11 to 4 frames; 4 remain.",
            "Opening: 43 of 272 sprinkler heads appear more than 1 s after their pipe (pipes now reach heads earlier); none appears before its pipe.",
            "Coordination markers and callouts are readable on desktop at full-sheet scale; on mobile the callout text (about 12 px caps) is small.",
            "Short vertical pipe pairs at the slab edge in 3D are L03 heating / chilled water flow-return riser segments (8 objects); with the facade hidden they read as free-standing."]),
        ("open_items_carried", J91.get("open_items_carried"))])
    os.makedirs(rep_dir, exist_ok=True)
    js = json.dumps(J, indent=1, ensure_ascii=False, default=float)
    with open(os.path.join(rep_dir, TXT_J), "w", encoding="utf-8") as fh:
        fh.write(js)
    p4.write_text_block(TXT_J, js)
    sc["HBC_S93_ANIMATION"] = f"frames 1-{F_C1} at {FPS} fps (09.2 REV2 opening + coordination + 2D-to-3D)"
    sc.frame_set(1)
    if a["save"]:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out, copy=True, compress=True)
    print(f"Stage 09.3: saved {out if a['save'] else '(no save)'} ({time.time() - t0:.1f} s)")


# =============================================================================
# 8. LOCAL PREVIEW (render of the saved file, nothing saved)
# =============================================================================
def frame_diff(mp4, out_txt):
    ffm = shutil.which("ffmpeg")
    if not ffm:
        return None
    vf = ("scale=480:270,tblend=all_mode=difference,signalstats,metadata=print:key=lavfi.signalstats.YAVG:"
          f"file={os.path.basename(out_txt)}")         # relative path: no drive-colon escaping in the filter string
    subprocess.run([ffm, "-y", "-loglevel", "error", "-i", mp4, "-vf", vf, "-f", "null", "-"], check=True,
                   cwd=os.path.dirname(out_txt))
    vals = []
    with open(out_txt, encoding="utf-8") as fh:
        for ln in fh:
            if "YAVG=" in ln:
                vals.append(float(ln.split("=")[1]))
    a = np.array(vals)
    spikes = []
    for i in range(len(a)):
        win = np.concatenate([a[max(0, i - 6): i], a[i + 1: i + 7]])
        if len(win) and a[i] > 2.0 and a[i] > 3.0 * max(float(np.median(win)), 0.3):
            spikes.append({"frame": i + 2, "yavg": round(float(a[i]), 2), "median_around": round(float(np.median(win)),
                                                                                              2)})
    return {"max": round(float(a.max()), 2), "p99": round(float(np.percentile(a, 99)), 2),
            "spikes": spikes[:40], "n_spikes": len(spikes),
            "metric": "mean luma difference of consecutive frames at 480x270 (0-255)"}


def render(argv):
    sc = bpy.context.scene
    if bpy.data.objects.get(CAM3D) is None:
        raise RuntimeError("Stage 09.3 file expected (CAM_S93_3D).")
    out = os.path.abspath(argv[argv.index("--render") + 1])
    samples = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 32
    os.makedirs(out, exist_ok=True)
    s92.engine_setup(sc, samples)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *RES, 100
    log = {"engine": "EEVEE", "samples": samples, "resolution": list(RES), "fps": FPS}
    if "--bench" in argv:
        fl = [int(x) for x in argv[argv.index("--bench") + 1].split(",")] if len(argv) > argv.index("--bench") + 1 \
            and argv[argv.index("--bench") + 1][0].isdigit() else [1, 600, 700, 860, 875, 900, 940, 980, 1020]
        tt = {}
        for f in fl:
            sc.frame_set(f)
            sc.render.filepath = os.path.join(out, f"bench_f{f:04d}.png")
            t = time.time()
            bpy.ops.render.render(write_still=True)
            tt[f] = round(time.time() - t, 2)
        log["bench_s_per_frame"] = tt
        print("Stage 09.3 bench:", json.dumps(log))
        return
    fa, fb = (int(argv[argv.index("--frames") + 1]), int(argv[argv.index("--frames") + 2])) if "--frames" in argv \
        else (1, F_C1)
    fdir = os.path.join(out, "frames_1920x1080")
    os.makedirs(fdir, exist_ok=True)
    sc.frame_start, sc.frame_end = fa, fb
    sc.render.filepath = os.path.join(fdir, "f_####")
    sc.render.use_overwrite = "--overwrite" in argv
    t = time.time()
    if "--reuse-frames" in argv:      # finish an interrupted run: time taken from the PNG write times
        mt = [os.path.getmtime(os.path.join(fdir, f"f_{f:04d}.png")) for f in range(fa, fb + 1)]
        log.update({"frames": [fa, fb], "render_s": round(max(mt) - min(mt), 1),
                    "render_s_note": "first-to-last frame write time of the full render"})
    else:
        bpy.ops.render.render(animation=True)
        log.update({"frames": [fa, fb], "render_s": round(time.time() - t, 1)})
    log["s_per_frame"] = round(log["render_s"] / (fb - fa + 1), 3)
    if (fa, fb) != (1, F_C1) and "--finish" not in argv:
        print("Stage 09.3 preview (partial):", json.dumps(log))
        return
    seq = os.path.join(fdir, "f_%04d.png")
    mp4 = os.path.join(out, MP4)
    t = time.time()
    s92.ffmpeg("-framerate", str(FPS), "-i", seq, "-c:v", "libx264", "-preset", "slow",
               "-crf", "16", "-pix_fmt", "yuv420p", "-r", str(FPS), "-movflags", "+faststart", mp4)
    log.update({"encode_s": round(time.time() - t, 1), "mp4": MP4, "mp4_bytes": os.path.getsize(mp4)})
    st = {}
    for s in STILL_S:
        f = min(s * FPS + 1, F_C1)
        name = f"HBC_S93_still_{s:02d}s_f{f:04d}.png"
        shutil.copyfile(os.path.join(fdir, f"f_{f:04d}.png"), os.path.join(out, name))
        st[name] = {"frame": f, "seconds": round((f - 1) / FPS, 3)}
    log["stills"] = st
    lab = ("drawtext=fontfile='C\\:/Windows/Fonts/arialbd.ttf':text='%{eif\\:floor((n+1)/2)\\:d}.%{eif\\:mod(n+1"
           "\\,2)*5\\:d} s':x=8:y=8:fontsize=18:fontcolor=white:box=1:boxcolor=0x161b21@0.85:boxborderw=4")
    vf = f"select='not(mod(n+1\\,30))',scale=320:180,{lab},tile=6x6:padding=4:margin=4:color=0x8c9399"
    s92.ffmpeg("-framerate", str(FPS), "-i", seq, "-vf", vf, "-frames:v", "1", os.path.join(out, CONTACT))
    log["contact_sheet"] = {"file": CONTACT, "interval_s": 0.5, "tiles": F_C1 // 30}
    clips = {}
    for name, a, b in CLIPS:
        cn = os.path.join(out, f"HBC_S93_boundary_{name}.mp4")
        cq = os.path.join(out, f"HBC_S93_boundary_{name}_quarter_speed.mp4")
        s92.ffmpeg("-framerate", str(FPS), "-start_number", str(a), "-i", seq, "-frames:v", str(b - a + 1),
                   "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p", cn)
        s92.ffmpeg("-i", cn, "-vf", "setpts=4*PTS", "-r", str(FPS), "-c:v", "libx264", "-crf", "16", "-pix_fmt",
                   "yuv420p", cq)
        clips[name] = {"frames": [a, b], "normal": os.path.basename(cn), "quarter_speed": os.path.basename(cq)}
    log["boundary_clips"] = clips
    log["frame_difference"] = frame_diff(mp4, os.path.join(out, "frame_diff_yavg.txt"))
    rep = os.path.join(HERE, REPORT_DIR, TXT_J)
    if os.path.isfile(rep):
        with open(rep, encoding="utf-8") as fh:
            J = json.load(fh, object_pairs_hook=OrderedDict)
        J["preview"] = {**log, "output_dir": os.path.basename(out)}
        with open(rep, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(J, indent=1, ensure_ascii=False))
    print("Stage 09.3 preview:", json.dumps(log))


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if "--render" in argv:
        render(argv)
    else:
        build(p4.parse_args(sys.argv), fix="--no-fix" not in argv)


if __name__ == "__main__":
    main()
