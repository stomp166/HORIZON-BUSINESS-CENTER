"""HORIZON BUSINESS CENTER - Stage 09.5: courtyard exit and full-building MEP reveal (frames 1231-1680, 20.5-28 s).

Opens the approved HORIZON_BC_STAGE_09_4.blend read-only. Frames 1-1230 stay exactly as approved; the same camera
(CAM_S93_3D) is re-keyed from frame 1231, blended C2 out of its evaluated 09.4 motion (position, velocity,
acceleration, angles and rates at 1230), so there is no camera switch and no stop.

* 1231-1320 (20.5-22 s): refined courtyard exit - the view swings to the east wing earlier and looks up, so the
  frame keeps the slab edge, overhead services and the opposite wing instead of the empty north opening.
* 1321-1410 (22-23.5 s): rise in the north courtyard looking slightly up at the east wing: services repeated on
  every floor.
* 1411-1500 (23.5-25 s): still rising, the view turns to the link block and tips down to an elevated view; the
  camera starts to move back (north) between the wings.
* 1501-1620 (25-27 s): accelerating pull-back out of the courtyard opening, rising; all six floors and the roof.
* 1621-1680 (27-28 s): smooth deceleration into the final three-quarter view from the north-north-west, building
  left of centre, lower-right 25 % x 30 % kept free for the Stage 09.6 statistics; slow residual drift.

Presentation only (reversible, geometry / IDs / materials of the model unchanged):
* Floor slabs L02-L06 fade to a light translucent veil from the top floor down (24.6-26.9 s): linked duplicates
  (same mesh data) with one blended fade material each are swapped in while still fully opaque; the originals keep
  their materials and are hidden from that frame. Roof, L01 slab, columns and cores stay opaque.
* The site ground plane comes in unobtrusively (20.55-21.55 s): unlit object-level material, background colour at
  the start and in the far field (no edge, no horizon line), light grey near the building with a soft contact
  shade along the H footprint; corrected elevation -0.21 kept.
* The HORIZON / BUSINESS CENTER sign exists only on the south face of the roof core; linked copies of the same
  text data are placed on the north face (seen in the final view) and fade in.
* The two full-height MCW risers inside the core are shown again; the L02-L06 riser bracket object stays hidden.

Build:
    blender -b HORIZON_BC_STAGE_09_4.blend --python-exit-code 1 -P horizon_bc_stage9_5_reveal.py -- \
        [--out PATH] [--reports DIR] [--no-save]
Local preview of the saved file (nothing is saved):
    blender -b HORIZON_BC_STAGE_09_5.blend --python-exit-code 1 -P horizon_bc_stage9_5_reveal.py -- \
        --render DIR [--samples N] [--draft] [--frames A B] [--prev-frames DIR] [--stills-only F ...]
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
s94 = importlib.import_module("horizon_bc_stage9_4_flythrough")
s93, s92, s91, p4 = s94.s93, s94.s92, s94.s91, s94.p4

# =============================================================================
# 0. CONSTANTS
# =============================================================================
STAGE = "9.5"
FPS, RES, PROJECT_END = s93.FPS, s93.RES, s93.PROJECT_END
F_KEEP, F0, F1 = 1230, 1231, 1680
CAM = s93.CAM3D
REPORT_DIR, TXT_J = "HBC_Stage9_5_Reports", "HBC_Stage9_5_Reveal.json"
DEFAULT_OUT = os.path.join("..", "HBC_Stage9_5_Deliverables", "HORIZON_BC_STAGE_09_5.blend")
PREV_FRAMES = os.path.join("..", "HBC_Stage9_4_Deliverables", "previews", "frames_all_1920x1080")
MP4 = "HBC_S95_preview_1920x1080_60fps.mp4"
REVEAL_MP4 = "HBC_S95_reveal_20-28s_1920x1080_60fps.mp4"
CONTACT = "HBC_S95_contact_sheet_20-28s.png"
FINAL_PNG, FINAL_GUIDE = "HBC_S95_final_composition.png", "HBC_S95_final_composition_guide.png"
ROUTE_PNG = "HBC_S95_camera_route_top.png"
STILL_S = [21, 22, 23, 24, 25, 26, 27, 28]
CLIPS = (("exit", 1170, 1350), ("reveal", 1440, 1660))   # exit clip covers 1 s either side of the 1230 / 1231 join

# camera: blend out of the 09.4 motion, geometric route + C2 speed profile, look-at target track
BLEND_POS, BLEND_ROT = 0.8, 0.8               # s: C2 (smootherstep) blend from the 09.4 curves after frame 1230
WAYPOINTS = [(15.3, 44.0, 10.45),             # 09.4 exit line, turning right toward the courtyard
             (17.0, 45.9, 10.62),             # west-wing inner face between columns F-3 / G-3
             (19.6, 47.3, 11.40),             # in the north courtyard, 2.4 m clear of the L04 slab edge, rising
             (21.4, 49.5, 14.00),
             (22.4, 53.0, 17.00),             # rising past L05 / L06, east wing ahead, drifting north
             (22.6, 57.5, 20.00),
             (21.8, 62.5, 22.80),             # moving back between the wings (wing faces 4.6 / 19.8 m away)
             (9.8, 88.8, 30.30),              # straight pull-back line past the west-wing end to the final view
             (-2.2, 115.2, 37.80)]            # + final camera position and a short run-out beyond it
CURVE_SIGMA = 1.5                             # m, curvature smoothing along the route (as 09.4)
WIDE_SIGMA, WIDE_FROM = 6.0, (10.0, 22.0)     # m: wider smoothing once outside (arc length from 1230)
SPEED = [(21.2, 5.2), (22.0, 5.0)]          # (s, m/s): courtyard exit and start of the rise
T_BELL, V_BELL0 = 22.8, 5.3                   # from here: v = V_BELL0 -> V_END (smootherstep) + A sin^2 (one smooth
V_END = 2.5                                   # bell, amplitude A solved to land on the final view); residual drift
LOOK = [(20.95, (40.0, 58.0, 14.0)),          # east wing, north half: swing right early (empty north opening)
        (21.6, (42.0, 52.0, 17.0)),           # east wing inner face, upper floors
        (22.5, (42.0, 48.0, 20.5)),
        (23.3, (41.0, 45.0, 21.0)),           # inner corner east wing / link
        (24.5, (40.0, 43.0, 15.0)),           # tipping down past the corner (core kept off the frame centre)
        (25.6, (36.0, 39.0, 12.0))]           # toward the building centre; then the final aim
LOOK_D0 = 25.0                                # m: start target on the 09.4 line of sight at 1230
CENTRE = (29.4, 33.6, 12.0)
FINAL = {"bearing_deg": 112.0, "elevation_deg": 16.0, "width": 0.70, "height": 0.78, "u_min": 0.05,
         "v_centre": 0.56, "free_lower_right": (0.75, 0.30)}   # chosen from six low-res candidates
CLEAR_R = 0.6

# presentation reveal
SLAB_FADE = OrderedDict([("L06", 24.6), ("L05", 24.85), ("L04", 25.1), ("L03", 25.35), ("L02", 25.6)])  # start (s)
FADE_DUR, ALPHA_MIN = 1.3, 0.22
XFADE, DUP_LIFT = 0.45, 0.004                 # s cross-fade of the duplicate over the original; m lift (no z-fight)
GROUND = "SITE_Ground_Plane"
GROUND_FADE = (20.55, 21.55)                  # s
BG = (0.80, 0.812, 0.83)                      # 09.3 camera-ray background (linear)
GROUND_NEAR = (0.70, 0.712, 0.73)
GROUND_FAR = (60.0, 170.0)                    # m from CENTRE: fades into the background colour
CONTACT_K, CONTACT_D = 0.16, 2.2
FOOTPRINT = ((-0.4, -0.4, 17.2, 67.6), (41.6, -0.4, 59.2, 67.6), (17.2, 24.8, 41.6, 42.4))   # H: wings + link
SIGNS = ("SIGN_Horizon", "SIGN_BusinessCenter")
SIGN_Y_NORTH = 42.86                          # roof core north face (42.80) + 0.06, as the south sign
SIGN_FADE = (24.9, 25.9)
RESTORE = ("PLB_Pipe_MCW-E-L03-01481", "PLB_Pipe_MCW-W-L03-00034")
F_RESTORE = 1501
KEEP_HIDDEN = ("HVAC_RiserFloorBrackets_SUP-WE-L02-L06-03465",)
MARKERS = [("S95_COURTYARD_EXIT", F0), ("S95_RISE", 1321), ("S95_PULLBACK", 1411), ("S95_REVEAL", 1501),
           ("S95_FINAL", 1621), ("S96_START", F1 + 1)]


def t_of(f):
    return (np.asarray(f, float) - 1.0) / FPS


def smoother(x):
    return s93.smoother(x)


# =============================================================================
# 1. CAMERA
# =============================================================================
def series(cam, frames):
    """Keyed camera curves at (fractional) frames."""
    fcs = {(fc.data_path, fc.array_index): fc for fc in s92.fcurves(cam)}
    loc = np.array([[fcs[("location", i)].evaluate(f) for i in range(3)] for f in frames])
    rot = np.array([[fcs[("rotation_euler", i)].evaluate(f) for i in range(3)] for f in frames])
    return loc, rot


def state(cam, f):
    loc, rot = series(cam, np.arange(f - 4, f + 1))
    h = 1.0 / FPS

    def d1(a):
        return (3 * a[-1] - 4 * a[-2] + a[-3]) / (2 * h)

    def d2(a):
        return (2 * a[-1] - 5 * a[-2] + 4 * a[-3] - a[-4]) / (h * h)

    return {"loc": loc[-1], "vel": d1(loc), "acc": d2(loc), "rot": rot[-1], "rot_rate": d1(rot), "rot_acc": d2(rot)}


def basis(yaw, tilt):
    """Camera forward / right / up for Blender Euler (tilt, 0, yaw - pi/2)."""
    st, ct, sy, cy = math.sin(tilt), math.cos(tilt), math.sin(yaw), math.cos(yaw)
    d = np.array([st * cy, st * sy, -ct])
    r = np.array([sy, -cy, 0.0])
    return d, r, np.cross(r, d)


def project(loc, yaw, tilt, P, tx, ty):
    d, r, u = basis(yaw, tilt)
    Q = np.asarray(P, float) - np.asarray(loc, float)
    z = np.maximum(Q @ d, 1e-6)
    return 0.5 + (Q @ r) / z / (2 * tx), 0.5 + (Q @ u) / z / (2 * ty)


def building_points(dense=False):
    """H footprint boxes (wings, link) to the parapet and the roof core: corners, or a dense surface sample."""
    boxes = [(*b[:2], -0.2, *b[2:], 25.1) for b in FOOTPRINT] + [(25.05, 24.4, 23.75, 33.75, 42.8, 28.0)]
    out = []
    for x0, y0, z0, x1, y1, z1 in boxes:
        n = 14 if dense else 2
        xs, ys, zs = np.linspace(x0, x1, n), np.linspace(y0, y1, n), np.linspace(z0, z1, n)
        for a in (x0, x1):
            out += [(a, y, z) for y in ys for z in zs]
        for b in (y0, y1):
            out += [(x, b, z) for x in xs for z in zs]
        for c in (z0, z1):
            out += [(x, y, c) for x in xs for y in ys]
    return np.unique(np.round(np.array(out), 3), axis=0)


def fit_final(tx, ty):
    """Final camera: on the chosen bearing / elevation from the building centre, distance and aim solved so the
    building spans FINAL width / height, starts at u_min and is centred at v_centre (free lower right)."""
    P, C = building_points(), np.array(CENTRE)
    b, e = math.radians(FINAL["bearing_deg"]), math.radians(FINAL["elevation_deg"])
    dirc = np.array([math.cos(e) * math.cos(b), math.cos(e) * math.sin(b), math.sin(e)])
    yaw0, tilt0 = math.atan2(-dirc[1], -dirc[0]), math.pi / 2 - e
    R, dy, dt = 100.0, 0.0, 0.0
    for _ in range(40):
        F = C + R * dirc
        u, v = project(F, yaw0 + dy, tilt0 + dt, P, tx, ty)
        R *= max((u.max() - u.min()) / FINAL["width"], (v.max() - v.min()) / FINAL["height"]) ** 0.7
        dy -= (u.min() - FINAL["u_min"]) * 2 * math.atan(tx) * 0.8
        dt += ((v.min() + v.max()) / 2 - FINAL["v_centre"]) * 2 * math.atan(ty) * 0.8
    F = C + R * dirc
    return F, yaw0 + dy, tilt0 + dt, round(R, 2)


def route_curve(start, tangent, pts):
    """09.4 route machinery (C2 quintic Hermite through the waypoints, Gaussian curvature smoothing) on the 09.5
    waypoints."""
    keep = s94.WAYPOINTS, s94.CURVE_SIGMA
    try:
        s94.WAYPOINTS, s94.CURVE_SIGMA = [tuple(map(float, p)) for p in pts], CURVE_SIGMA
        sm, S, W = s94._hermite_curve({"loc": np.asarray(start, float), "vel": np.asarray(tangent, float)})
    finally:
        s94.WAYPOINTS, s94.CURVE_SIGMA = keep
    # wide curvature smoothing for the fast outdoor part only (weight 0 inside the building, 1 from WIDE_FROM[1] m)
    ds = float(S[1] - S[0]) if S[1] > S[0] else 0.01
    sig = WIDE_SIGMA / ds
    ker = np.exp(-0.5 * (np.arange(-int(4 * sig), int(4 * sig) + 1) / sig) ** 2)
    ker /= ker.sum()
    h = len(ker) // 2
    k = np.arange(1, h + 1)[:, None]
    t0v, t1v = sm[1] - sm[0], sm[-1] - sm[-2]
    pad = np.concatenate([sm[0] - t0v * k[::-1], sm, sm[-1] + t1v * k])
    wide = np.stack([np.convolve(pad[:, j], ker, mode="valid") for j in range(3)], axis=1)
    w = smoother((S - WIDE_FROM[0]) / (WIDE_FROM[1] - WIDE_FROM[0]))[:, None]
    out = (1 - w) * sm + w * wide
    S2 = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(out, axis=0), axis=1))])
    return out, S2, W


def speed_profile(tg, t0, v0, a0, amp):
    """C2 speed: knots from the inherited 09.4 speed / acceleration to T_BELL, then one smooth bell (accelerating
    pull-back, deceleration into the final view, residual drift V_END)."""
    ts = [t0] + [t for t, _v in SPEED] + [T_BELL]
    vs = [v0] + [v for _t, v in SPEED] + [V_BELL0]
    m, acc = s93.knot_slopes(ts, vs, a0, 0.0)
    v = s93.piecewise(tg, [(ts[k], vs[k], m[k], acc[k] if 0 < k < len(ts) - 1 else 0.0) for k in range(len(ts))])
    x = np.clip((tg - T_BELL) / (float(t_of(F1)) - T_BELL), 0.0, 1.0)
    bell = V_BELL0 + (V_END - V_BELL0) * smoother(x) + amp * np.sin(math.pi * x) ** 2
    return np.where(tg < T_BELL, v, bell)


def flight_path(cam, tx, ty):
    st = state(cam, F_KEEP)
    t0, t1 = float(t_of(F_KEEP)), float(t_of(F1))
    F, yawF, tiltF, R = fit_final(tx, ty)
    run = F + 15.0 * (F - np.array(WAYPOINTS[-1])) / np.linalg.norm(F - np.array(WAYPOINTS[-1]))
    pts, S, _W = route_curve(st["loc"], st["vel"], WAYPOINTS + [tuple(F), tuple(run)])
    sF = float(S[int(np.argmin(np.linalg.norm(pts - F, axis=1)))])
    v0 = float(np.linalg.norm(st["vel"]))
    a0 = float(np.dot(st["acc"], st["vel"]) / v0)
    tg = t0 + np.arange(0, int(round((t1 - t0) * 240)) + 1) / 240.0      # frame times are every 4th sample
    lo, hi = 0.0, 120.0
    for _ in range(60):                                                  # bell amplitude: land on F
        scale = 0.5 * (lo + hi)
        vg = speed_profile(tg, t0, v0, a0, scale)
        sg = np.concatenate([[0.0], np.cumsum((vg[1:] + vg[:-1]) / 2.0 * np.diff(tg))])
        lo, hi = (scale, hi) if sg[-1] < sF else (lo, scale)
    if sg[-1] > S[-1]:
        raise RuntimeError("speed profile runs past the end of the route curve")
    pos_n = np.stack([np.interp(sg, S, pts[:, j]) for j in range(3)], axis=1)
    vel_n = np.gradient(pos_n, tg, axis=0)
    # look-at target track: from the 09.4 line of sight through LOOK to the final aim (C2, no overshoot)
    d0, _r, _u = basis(st["rot"][2] + math.pi / 2, st["rot"][0])
    dF, _r, _u = basis(yawF, tiltF)
    TF = F + dF * float(np.linalg.norm(F - np.array(CENTRE)))
    tt = [t0] + [t for t, _p in LOOK] + [t1]
    TP = [st["loc"] + LOOK_D0 * d0] + [np.array(p, float) for _t, p in LOOK] + [TF]
    h = 1e-3                                          # start slope: the 09.4 line of sight keeps turning
    d0h, _r, _u = basis(st["rot"][2] + math.pi / 2 + st["rot_rate"][2] * h, st["rot"][0] + st["rot_rate"][0] * h)
    T0v = st["vel"] + LOOK_D0 * (d0h - d0) / h
    tgt = np.zeros((len(tg), 3))
    for j in range(3):
        m, acc = s93.knot_slopes(tt, [p[j] for p in TP], float(T0v[j]), float(vel_n[-1, j]))
        tgt[:, j] = s93.piecewise(tg, [(tt[k], TP[k][j], m[k], acc[k] if 0 < k < len(tt) - 1 else 0.0)
                                       for k in range(len(tt))])
    dv = tgt - pos_n
    yaw_n = np.unwrap(np.arctan2(dv[:, 1], dv[:, 0]))
    tilt_n = math.pi / 2 + np.arctan2(dv[:, 2], np.hypot(dv[:, 0], dv[:, 1]))
    # C2 blend out of the evaluated 09.4 curves (1230 -> 1230 + BLEND)
    fq = 1.0 + tg * FPS
    nb = int(np.searchsorted(tg, t0 + max(BLEND_POS, BLEND_ROT))) + 1
    loc4, rot4 = series(cam, fq[:nb])
    yaw4 = rot4[:, 2] + math.pi / 2
    yaw_n += 2 * math.pi * round((yaw4[0] - yaw_n[0]) / (2 * math.pi))
    wp = smoother((tg - t0) / BLEND_POS)[:, None]
    wr = smoother((tg - t0) / BLEND_ROT)
    pos = pos_n.copy()
    pos[:nb] = (1 - wp[:nb]) * loc4 + wp[:nb] * pos_n[:nb]
    yaw, tilt = yaw_n.copy(), tilt_n.copy()
    yaw[:nb] = (1 - wr[:nb]) * yaw4 + wr[:nb] * yaw_n[:nb]
    tilt[:nb] = (1 - wr[:nb]) * rot4[:, 0] + wr[:nb] * tilt_n[:nb]
    idx = np.arange(0, len(tg), 4)
    rot = np.stack([tilt[idx], np.zeros(len(idx)), yaw[idx] - math.pi / 2], axis=1)
    kn = []
    for x in [t0, *[t for t, _v in SPEED], *np.arange(T_BELL, t1, 0.5), t1]:
        k = min(int(round((x - t0) * 240)), len(tg) - 1)
        kn.append({"frame": int(round(x * FPS + 1)), "s": round(float(x), 3), "speed_m_s": round(float(vg[k]), 2),
                   "camera": [round(float(c), 2) for c in pos[k]], "distance_m": round(float(sg[k]), 2)})
    return {"frames": np.arange(F_KEEP, F1 + 1), "loc": pos[idx], "rot": rot, "state": st, "knots": kn,
            "bell_amplitude_m_s": round(scale, 3), "length_m": round(float(sg[-1]), 2),
            "final_fit": {"camera": [round(float(c), 3) for c in F], "yaw_deg": round(math.degrees(yawF), 3),
                          "tilt_deg": round(math.degrees(tiltF), 3), "distance_from_centre_m": R},
            "targets": [[round(float(c), 2) for c in p] for p in TP]}


def key_camera(cam, path):
    for fc in s92.fcurves(cam):
        if fc.data_path in ("location", "rotation_euler"):
            for kp in [kp for kp in fc.keyframe_points if kp.co[0] > F_KEEP + 0.5][::-1]:
                fc.keyframe_points.remove(kp)
    for k, f in enumerate(path["frames"]):
        if f <= F_KEEP:
            continue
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
    fr = np.arange(1200, F1 + 1)
    loc, rot = series(cam, fr)
    h = 1.0 / FPS
    v = np.diff(loc, axis=0) / h
    a = np.diff(v, axis=0) / h
    jerk = np.diff(a, axis=0) / h
    sp = np.linalg.norm(v, axis=1)
    rr = np.degrees(np.diff(rot, axis=0)) / h
    ra = np.diff(rr, axis=0) / h
    i0 = int(np.where(fr == F_KEEP)[0][0])
    m, ma = fr[1:] > F_KEEP, fr[1:-1] >= F_KEEP
    bd = {"speed_m_s": [round(float(x), 3) for x in sp[i0 - 3:i0 + 4]],
          "yaw_rate_deg_s": [round(float(x), 3) for x in rr[i0 - 3:i0 + 4, 2]],
          "tilt_rate_deg_s": [round(float(x), 3) for x in rr[i0 - 3:i0 + 4, 0]],
          "max_step_change_speed_m_s": round(float(np.abs(np.diff(sp[i0 - 3:i0 + 4])).max()), 4),
          "max_step_change_accel_m_s2": round(float(np.abs(np.diff(np.linalg.norm(a[i0 - 3:i0 + 3], axis=1)))
                                                    .max()), 4),
          "max_step_change_rate_deg_s": round(float(np.abs(np.diff(rr[i0 - 3:i0 + 4], axis=0)).max()), 4),
          "rate_steps_across_join_deg_s": round(float(np.abs(np.diff(rr[i0 - 1:i0 + 3], axis=0)).max()), 4),
          "rate_steps_before_join_deg_s": round(float(np.abs(np.diff(rr[i0 - 4:i0], axis=0)).max()), 4),
          "accel_steps_across_join_m_s2": round(float(np.abs(np.diff(np.linalg.norm(a[i0 - 1:i0 + 2], axis=1)))
                                                      .max()), 4),
          "accel_steps_before_join_m_s2": round(float(np.abs(np.diff(np.linalg.norm(a[i0 - 4:i0], axis=1)))
                                                      .max()), 4)}
    smp = {}
    for f in (1231, 1250, 1261, 1280, 1300, 1321, 1350, 1381, 1411, 1441, 1471, 1501, 1531, 1561, 1591, 1621,
              1651, 1679):
        k = int(np.where(fr == f)[0][0])
        smp[str(f)] = {"s": round(float(t_of(f)), 2), "speed_m_s": round(float(sp[k]), 2),
                       "camera": [round(float(c), 2) for c in loc[k]],
                       "yaw_deg": round(math.degrees(rot[k, 2]) + 90.0, 1),
                       "pitch_deg": round(math.degrees(rot[k, 0]) - 90.0, 1)}
    return {"boundary_f1230_f1231": bd, "samples": smp,
            "speed_m_s_range": [round(float(sp[m].min()), 2), round(float(sp[m].max()), 2)],
            "max_accel_m_s2": round(float(np.linalg.norm(a[ma], axis=1).max()), 2),
            "max_accel_frame": int(fr[1:-1][ma][int(np.argmax(np.linalg.norm(a[ma], axis=1)))]),
            "accel_per_30_frames_m_s2": [round(float(x), 1) for x in np.linalg.norm(a[ma], axis=1)[::30]],
            "tangential_accel_per_30_frames_m_s2": [round(float(x), 1) for x in (np.diff(sp) / h)[ma][::30]],
            "max_jerk_m_s3": round(float(np.linalg.norm(jerk[fr[1:-2] > F_KEEP], axis=1).max()), 1),
            "max_yaw_rate_deg_s": round(float(np.abs(rr[m, 2]).max()), 1),
            "max_tilt_rate_deg_s": round(float(np.abs(rr[m, 0]).max()), 1),
            "max_yaw_accel_deg_s2": round(float(np.abs(ra[ma, 2]).max()), 1),
            "max_tilt_accel_deg_s2": round(float(np.abs(ra[ma, 0]).max()), 1),
            "max_roll_deg": round(float(np.degrees(np.abs(rot[fr >= F_KEEP, 1]).max())), 3),
            "lens_mm": cam.data.lens, "clip_m": [cam.data.clip_start, cam.data.clip_end],
            "end_speed_m_s": round(float(sp[-1]), 3),
            "end_velocity_m_s": [round(float(x), 3) for x in v[-1]]}


def final_framing(cam, tx, ty):
    loc, rot = series(cam, [F1])
    yaw, tilt = rot[0, 2] + math.pi / 2, rot[0, 0]
    u, v = project(loc[0], yaw, tilt, building_points(dense=True), tx, ty)
    fu, fv = FINAL["free_lower_right"]
    inside = int(((u > fu) & (v < fv)).sum())
    return {"frame": F1, "camera": [round(float(c), 2) for c in loc[0]], "u_range": [round(float(u.min()), 3),
            round(float(u.max()), 3)], "v_range": [round(float(v.min()), 3), round(float(v.max()), 3)],
            "width_fraction": round(float(u.max() - u.min()), 3),
            "centre_u": round(float((u.max() + u.min()) / 2), 3),
            "reserved_lower_right": {"u_from": fu, "v_below": fv, "building_points_inside": inside},
            "cropped": bool(u.min() < 0 or u.max() > 1 or v.min() < 0 or v.max() > 1),
            "distance_to_centre_m": round(float(np.linalg.norm(loc[0] - np.array(CENTRE))), 1)}


# =============================================================================
# 2. PRESENTATION REVEAL
# =============================================================================
def _clock(nt, name):
    """Value node keyed LINEAR so it outputs the scene time in seconds."""
    n = nt.nodes.new("ShaderNodeValue")
    n.name = n.label = name
    for f in (1, PROJECT_END):
        n.outputs[0].default_value = float(t_of(f))
        n.outputs[0].keyframe_insert("default_value", frame=f)
    return n


def _ramp(nt, src, t_a, t_b, out_a, out_b, smooth=True):
    mr = nt.nodes.new("ShaderNodeMapRange")
    mr.interpolation_type = "SMOOTHERSTEP" if smooth else "LINEAR"
    mr.clamp = True
    nt.links.new(src, mr.inputs["Value"])
    mr.inputs["From Min"].default_value, mr.inputs["From Max"].default_value = t_a, t_b
    mr.inputs["To Min"].default_value, mr.inputs["To Max"].default_value = out_a, out_b
    return mr.outputs["Result"]


def fade_group():
    """Shared node group: alpha of a slab duplicate from its object property s95_fade_t0 (s)."""
    ng = bpy.data.node_groups.new("S95_SLAB_FADE", "ShaderNodeTree")
    ng.interface.new_socket("Alpha", in_out="OUTPUT", socket_type="NodeSocketFloat")
    N, L = ng.nodes, ng.links
    go = N.new("NodeGroupOutput")
    clk = _clock(ng, "T")
    at = N.new("ShaderNodeAttribute")
    at.attribute_type, at.attribute_name = "OBJECT", "s95_fade_t0"
    x = N.new("ShaderNodeMath")
    x.operation = "SUBTRACT"
    L.new(clk.outputs[0], x.inputs[0])
    L.new(at.outputs["Fac"], x.inputs[1])
    mn = N.new("ShaderNodeMath")                       # cross-fade in over the original, then fade to the veil
    mn.operation = "MINIMUM"
    L.new(_ramp(ng, x.outputs[0], -XFADE, 0.0, 0.0, 1.0), mn.inputs[0])
    L.new(_ramp(ng, x.outputs[0], 0.0, FADE_DUR, 1.0, ALPHA_MIN), mn.inputs[1])
    L.new(mn.outputs[0], go.inputs["Alpha"])
    for fc in s92.fcurves(ng):
        s92.shape(fc, "LINEAR")
        fc.extrapolation = "LINEAR"
    return ng


def alpha_material(m, suffix, alpha_socket_fn):
    """Copy of material m whose surface is mix(transparent, surface, alpha), blended (no dither noise)."""
    mc = m.copy()
    mc.name = f"{m.name}_{suffix}"
    nt = mc.node_tree
    out = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL" and n.is_active_output)
    src = out.inputs["Surface"].links[0].from_socket
    tr, mx = nt.nodes.new("ShaderNodeBsdfTransparent"), nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(alpha_socket_fn(nt), mx.inputs[0])
    nt.links.new(tr.outputs[0], mx.inputs[1])
    nt.links.new(src, mx.inputs[2])
    nt.links.new(mx.outputs[0], out.inputs["Surface"])
    mc.surface_render_method = "BLENDED"
    with contextlib.suppress(AttributeError):
        mc.use_transparency_overlap = False
    with contextlib.suppress(AttributeError):
        mc.use_transparent_shadow = True
    return mc


def own_hide_keys(ob, keys):
    """Give the object its own hide_render action (the 09.3 / 09.4 actions are shared by many objects)."""
    ad = ob.animation_data_create()
    old = s92.fcurves(ob)
    if any(fc.data_path != "hide_render" for fc in old):
        raise RuntimeError(f"{ob.name}: unexpected animated channels {[fc.data_path for fc in old]}")
    ad.action = None
    for f, v in keys:
        ob.hide_render = v
        ob.keyframe_insert("hide_render", frame=int(f))
    for fc in s92.fcurves(ob):
        s92.shape(fc, "CONSTANT")
    ob.animation_data.action.name = f"S95_VIS_{ob.name}"[:63]


def first_visible(ob):
    fc = next((x for x in s92.fcurves(ob) if x.data_path == "hide_render"), None)
    if fc is None:
        return None if ob.hide_render else 1
    for kp in sorted(fc.keyframe_points, key=lambda k: k.co[0]):
        if kp.co[1] < 0.5:
            return int(kp.co[0])
    return None


def slab_fade(rendered):
    """Linked duplicates of the L02-L06 slabs (4 mm lifted) with a blended fade material: they cross-fade in over
    the originals (alpha 0 -> 1, the originals' screen-space shading is replaced gradually), the originals are hidden
    once the duplicate is opaque, then the duplicates fade to the translucent veil."""
    ng = fade_group()
    mats, rows = {}, []
    for ob in sorted(rendered, key=lambda o: o.name):
        lv = ob.get("HBC_VIS_LEVEL")
        if ob.get("HBC_VIS_GROUP") != "ARCH_SLABS" or lv not in SLAB_FADE:
            continue
        on = first_visible(ob)
        f_in = int(math.floor((SLAB_FADE[lv] - XFADE) * FPS)) + 1        # duplicate shown at alpha 0
        f_sw = int(math.ceil(SLAB_FADE[lv] * FPS)) + 1                    # original hidden under an opaque duplicate
        if on is None or on >= f_in:
            raise RuntimeError(f"{ob.name}: not visible before the cross-fade")
        dup = ob.copy()
        dup.name = f"{ob.name}_S95_FADE"
        for c in ob.users_collection:
            c.objects.link(dup)
        dup["s95_fade_t0"] = SLAB_FADE[lv]
        dup.delta_location = (0.0, 0.0, DUP_LIFT)
        dup.animation_data_clear()
        for sl in dup.material_slots:
            m = sl.material
            if m.name not in mats:
                mats[m.name] = alpha_material(m, "S95_FADE", lambda nt: _group_alpha(nt, ng))
            sl.link = "OBJECT"
            sl.material = mats[m.name]
        own_hide_keys(dup, [(1, True), (f_in - 1, True), (f_in, False)])
        own_hide_keys(ob, ([(1, True), (on - 1, True)] if on > 1 else []) + [(on, False), (f_sw - 1, False),
                                                                              (f_sw, True)])
        rows.append({"slab": ob.name, "level": lv, "visible_from": on, "duplicate": dup.name,
                     "duplicate_from_frame": f_in, "original_hidden_from_frame": f_sw,
                     "alpha_duplicate_at_first_frame": round(float(smoother(((f_in - 1) / FPS - SLAB_FADE[lv] + XFADE)
                                                                             / XFADE)), 4),
                     "alpha_duplicate_when_original_hidden": 1.0,
                     "crossfade_s": [round(SLAB_FADE[lv] - XFADE, 2), SLAB_FADE[lv]],
                     "fade_s": [SLAB_FADE[lv], round(SLAB_FADE[lv] + FADE_DUR, 2)],
                     "casts_shadow": bool(dup.visible_shadow)})
    return {"alpha_min": ALPHA_MIN, "crossfade_s": XFADE, "fade_duration_s": FADE_DUR, "lift_m": DUP_LIFT,
            "order": "top floor first (L06 -> L02), 0.25 s apart", "slabs": rows,
            "materials": sorted(m.name for m in mats.values()),
            "method": "linked duplicates (shared mesh data, lifted 4 mm) with object-level blended copies of the "
                      "slab materials cross-fade in over the originals; originals keep their materials and are "
                      "hidden once the duplicate is opaque (first draft: a direct swap showed a brightness step - "
                      "blended surfaces get no screen-space AO)"}


def _group_alpha(nt, ng):
    g = nt.nodes.new("ShaderNodeGroup")
    g.node_tree = ng
    return g.outputs["Alpha"]


def ground():
    ob = bpy.data.objects[GROUND]
    m = bpy.data.materials.new("S95_GROUND_PRESENTATION")
    m.use_nodes = True
    nt = m.node_tree
    N, L = nt.nodes, nt.links
    for n in list(N):
        if n.type != "OUTPUT_MATERIAL":
            N.remove(n)
    out = next(n for n in N if n.type == "OUTPUT_MATERIAL")
    geo = N.new("ShaderNodeNewGeometry")
    dmin = None
    for x0, y0, x1, y1 in FOOTPRINT:                    # distance outside the H footprint (union of boxes)
        sub = N.new("ShaderNodeVectorMath")
        sub.operation = "SUBTRACT"
        L.new(geo.outputs["Position"], sub.inputs[0])
        sub.inputs[1].default_value = ((x0 + x1) / 2, (y0 + y1) / 2, 0.0)
        ab = N.new("ShaderNodeVectorMath")
        ab.operation = "ABSOLUTE"
        L.new(sub.outputs[0], ab.inputs[0])
        q = N.new("ShaderNodeVectorMath")
        q.operation = "SUBTRACT"
        L.new(ab.outputs[0], q.inputs[0])
        q.inputs[1].default_value = ((x1 - x0) / 2, (y1 - y0) / 2, 100.0)
        mx = N.new("ShaderNodeVectorMath")
        mx.operation = "MAXIMUM"
        L.new(q.outputs[0], mx.inputs[0])
        mx.inputs[1].default_value = (0.0, 0.0, 0.0)
        ln = N.new("ShaderNodeVectorMath")
        ln.operation = "LENGTH"
        L.new(mx.outputs[0], ln.inputs[0])
        if dmin is None:
            dmin = ln.outputs["Value"]
        else:
            mn = N.new("ShaderNodeMath")
            mn.operation = "MINIMUM"
            L.new(dmin, mn.inputs[0])
            L.new(ln.outputs["Value"], mn.inputs[1])
            dmin = mn.outputs[0]
    ex = N.new("ShaderNodeMath")                        # contact shade 1 - K exp(-d / D)
    ex.operation = "MULTIPLY"
    L.new(dmin, ex.inputs[0])
    ex.inputs[1].default_value = -1.0 / CONTACT_D
    ep = N.new("ShaderNodeMath")
    ep.operation = "EXPONENT"
    L.new(ex.outputs[0], ep.inputs[0])
    sh = N.new("ShaderNodeMath")
    sh.operation = "MULTIPLY_ADD"
    L.new(ep.outputs[0], sh.inputs[0])
    sh.inputs[1].default_value, sh.inputs[2].default_value = -CONTACT_K, 1.0
    near = N.new("ShaderNodeVectorMath")
    near.operation = "SCALE"
    near.inputs[0].default_value = GROUND_NEAR
    L.new(sh.outputs[0], near.inputs["Scale"])
    dc = N.new("ShaderNodeVectorMath")                  # far field: background colour
    dc.operation = "DISTANCE"
    L.new(geo.outputs["Position"], dc.inputs[0])
    dc.inputs[1].default_value = (CENTRE[0], CENTRE[1], -0.21)
    far = _ramp(nt, dc.outputs["Value"], GROUND_FAR[0], GROUND_FAR[1], 0.0, 1.0)
    clk = _clock(nt, "T")
    fin = _ramp(nt, clk.outputs[0], GROUND_FADE[0], GROUND_FADE[1], 1.0, 0.0)
    w = N.new("ShaderNodeMath")                         # background weight = max(far, 1 - fade-in)
    w.operation = "MAXIMUM"
    L.new(far, w.inputs[0])
    L.new(fin, w.inputs[1])
    mix = N.new("ShaderNodeMix")
    mix.data_type = "RGBA"
    L.new(w.outputs[0], mix.inputs["Factor"])
    L.new(near.outputs[0], mix.inputs[6])
    mix.inputs[7].default_value = (*BG, 1.0)
    em = N.new("ShaderNodeEmission")
    L.new(mix.outputs[2], em.inputs["Color"])
    em.inputs["Strength"].default_value = 1.0
    L.new(em.outputs[0], out.inputs["Surface"])
    for fc in s92.fcurves(nt):
        s92.shape(fc, "LINEAR")
        fc.extrapolation = "LINEAR"
    for sl in ob.material_slots:
        sl.link = "OBJECT"
        sl.material = m
    ob.visible_shadow = False
    own_hide_keys(ob, [(1, True), (F_KEEP, True), (F0, False)])
    return {"object": ob.name, "elevation_m": round(s91.bbw(ob)[5], 3), "visible_from_frame": F0,
            "fade_in_s": list(GROUND_FADE), "material": m.name,
            "method": "object-level unlit material: background colour before the fade-in and beyond "
                      f"{GROUND_FAR[1]:.0f} m (no edge, no horizon line); light grey near the building with a soft "
                      f"contact shade (K {CONTACT_K}, {CONTACT_D} m) along the H footprint; casts no shadow"}


def signs():
    rows = []
    for nm in SIGNS:
        src = bpy.data.objects[nm]
        ob = bpy.data.objects.new(f"{nm}_S95_NORTH", src.data)          # same text data (existing branding)
        for c in src.users_collection:
            c.objects.link(ob)
        ob.location = (src.location.x, SIGN_Y_NORTH, src.location.z)
        ob.rotation_euler = (src.rotation_euler.x, 0.0, math.pi)
        ob.visible_shadow = False
        for sl in ob.material_slots:
            sl.link = "OBJECT"
            sl.material = alpha_material(src.material_slots[0].material, "S95_SIGN",
                                         lambda nt: _ramp(nt, _clock(nt, "T").outputs[0], *SIGN_FADE, 0.0, 1.0))
        for sl in ob.material_slots:
            for fc in s92.fcurves(sl.material.node_tree):
                s92.shape(fc, "LINEAR")
                fc.extrapolation = "LINEAR"
        own_hide_keys(ob, [(1, True), (int(SIGN_FADE[0] * FPS), True), (int(SIGN_FADE[0] * FPS) + 1, False)])
        bpy.context.view_layer.update()
        rows.append({"object": ob.name, "text": src.data.body, "data_shared_with": src.name,
                     "bbox": [round(x, 2) for x in s91.bbw(ob)], "fade_in_s": list(SIGN_FADE)})
    return {"north_face_copies": rows, "south_originals": "unchanged (hidden, face away from the final view)"}


def restore_risers():
    out = []
    for nm in RESTORE:
        ob = bpy.data.objects[nm]
        if ob.animation_data and ob.animation_data.action:
            own_hide_keys(ob, [(1, True), (F_RESTORE - 1, True), (F_RESTORE, False)])
        else:
            ob.animation_data_create()
            own_hide_keys(ob, [(1, True), (F_RESTORE - 1, True), (F_RESTORE, False)])
        ob["s94_on"] = 1.0
        ob.visible_shadow = False
        out.append({"object": nm, "z": [round(x, 2) for x in s91.bbw(ob)[2::3]], "visible_from": F_RESTORE})
    return out


# =============================================================================
# 3. CHECKS
# =============================================================================
def clearance(path, objs):
    from mathutils.bvhtree import BVHTree
    m = path["frames"] >= F0
    loc = path["loc"][m]
    dg = bpy.context.evaluated_depsgraph_get()
    bbs = np.array([s91.bbw(o) for o, _b in objs])
    lo, hi = bbs[:, :3], bbs[:, 3:]
    near = np.zeros(len(objs), bool)
    for p in loc[::2]:
        d = np.linalg.norm(np.maximum(np.maximum(lo - p, p - hi), 0.0), axis=1)
        near |= d < 8.0
    V, T, own = [], [], []
    for (ob, basis_), keep in zip(objs, near, strict=True):
        if not keep:
            continue
        vs, tris = s94._tris(ob, dg, basis_)
        b0 = len(V)
        V += vs
        T += [tuple(b0 + i for i in t) for t in tris]
        own += [ob.name] * len(tris)
    tree = BVHTree.FromPolygons(V, T)
    dmin, nearest, hits = np.full(len(loc), np.inf), [None] * len(loc), []
    for k, p in enumerate(loc):
        h = tree.find_nearest(Vector(p), 50.0)
        if h[0] is not None:
            dmin[k], nearest[k] = h[3], own[h[2]]
        if k:
            a, b = Vector(loc[k - 1]), Vector(p)
            d = b - a
            hh = tree.ray_cast(a, d.normalized(), d.length)
            if hh[0] is not None:
                hits.append({"frame": int(F0 + k), "object": own[hh[2]]})
    i = int(np.argmin(dmin))
    return {"frames": [F0, F1], "objects_tested": int(near.sum()), "triangles_tested": len(T),
            "radius_m": CLEAR_R, "min_distance_m": round(float(dmin[i]), 3), "at_frame": int(F0 + i),
            "nearest_object": nearest[i], "frames_below_radius": int((dmin < CLEAR_R).sum()),
            "step_ray_hits": hits[:20], "n_step_ray_hits": len(hits),
            "min_distance_per_15_frames": [round(float(x), 2) if np.isfinite(x) else None for x in dmin[::15]],
            "near_clip_m": bpy.data.objects[CAM].data.clip_start,
            "note": "objects farther than 8 m from every camera position are not tested (cannot be reached)",
            "ok": bool(dmin.min() > CLEAR_R and not hits)}


def hidden_mep(rendered):
    names = {o.name for o in rendered}
    rows = []
    for ob in bpy.data.objects:
        g = ob.get("HBC_VIS_GROUP")
        if not g or not g.startswith("MEP_") or ob.type not in ("MESH", "CURVE") or ob.name in names:
            continue
        rows.append((ob.name, [c.name for c in ob.users_collection][0]))
    by_coll = OrderedDict()
    for _n, c in rows:
        by_coll[c] = by_coll.get(c, 0) + 1
    return {"not_rendered_at_end": len(rows), "by_collection": by_coll,
            "kept_hidden_on_purpose": [n for n, _c in rows if n in KEEP_HIDDEN]}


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
    if cam is None or bpy.data.node_groups.get("S94_REVEAL_FRONT") is None or \
            bpy.data.node_groups.get("S95_SLAB_FADE") is not None:
        raise RuntimeError("Open the Stage 09.4 file (09.4 reveal present, Stage 09.5 not yet built).")
    sc = bpy.context.scene
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    tx = cam.data.sensor_width / 2.0 / cam.data.lens
    ty = tx * RES[1] / RES[0]
    keys_before = {(fc.data_path, fc.array_index): [tuple(kp.co) for kp in fc.keyframe_points if kp.co[0] <= F_KEEP]
                   for fc in s92.fcurves(cam)}
    path = flight_path(cam, tx, ty)
    key_camera(cam, path)
    keys_after = {(fc.data_path, fc.array_index): [tuple(kp.co) for kp in fc.keyframe_points if kp.co[0] <= F_KEEP]
                  for fc in s92.fcurves(cam)}
    l03, _hid, _sk, _multi = s93.l03_objects()
    levels, multi, _skipped = s94.reveal_objects()
    rendered = [o for v in l03.values() for o in v] + [o for v in levels.values() for o in v]
    slabs = slab_fade(rendered)
    gr = ground()
    sg = signs()
    rr = restore_risers()
    for nm, f in MARKERS:
        if sc.timeline_markers.get(nm) is None:
            sc.timeline_markers.new(nm, frame=f)
    objs = [(o, True) for v in l03.values() for o in v] + [(o, False) for v in levels.values() for o in v]
    checks = OrderedDict()
    st = path["state"]
    checks["start_state_f1230"] = {"location": [round(float(x), 4) for x in st["loc"]],
                                   "velocity_m_s": [round(float(x), 4) for x in st["vel"]],
                                   "acceleration_m_s2": [round(float(x), 4) for x in st["acc"]],
                                   "rotation_deg": [round(math.degrees(x), 4) for x in st["rot"]],
                                   "rotation_rate_deg_s": [round(math.degrees(x), 4) for x in st["rot_rate"]]}
    checks["keys_1_to_1230_unchanged"] = keys_before == keys_after
    checks["camera_motion"] = motion_report(cam)
    checks["camera_clearance"] = clearance(path, objs)
    checks["final_framing"] = final_framing(cam, tx, ty)
    checks["hidden_mep"] = hidden_mep(rendered + [bpy.data.objects[n] for n in RESTORE])
    checks["active_camera_markers"] = {m.name: m.camera.name for m in sc.timeline_markers if m.camera}
    J = OrderedDict([
        ("stage", STAGE), ("title", "Courtyard exit and full-building MEP reveal"),
        ("source_blend", os.path.basename(src)), ("output_blend", os.path.basename(out)),
        ("timeline", {"fps": FPS, "project_frames": PROJECT_END, "stage_frames": [F0, F1],
                      "seconds": [round(float(t_of(F0)), 3), round(float(t_of(F1)), 3)],
                      "frames_1_1230": "unchanged (approved 09.3 REV2 / 09.4 keys; approved renders reused)",
                      "frames_1231_1320": "09.4 exit re-keyed (refinement requested with Stage 09.5)"}),
        ("reference_events_recording_s", {
            "note": "phone recording runs about 1-1.5 s ahead of the animation it shows; sampled every 0.25 s",
            "exit_under_upper_slab_looking_up": [20.75, 21.25], "rise_facing_inner_corner": [21.5, 22.75],
            "passes_slab_white_frame": [23.0, 23.25], "high_view_down_into_corner": [23.5, 24.25],
            "pull_back_building_shrinks": [24.75, 25.75], "settled_three_quarter": [26.0, 26.5],
            "statistics_panel_appears": 26.75,
            "look": "translucent light slabs, blue ducts dominant, dark opaque roof, glass facades"}),
        ("segments", [
            {"frames": [1231, 1320], "s": [20.5, 22.0], "what": "refined courtyard exit, view swings to the east "
             "wing and looks up (slab edge, services, opposite wing in frame)"},
            {"frames": [1321, 1410], "s": [22.0, 23.5], "what": "rise in the north courtyard looking slightly up "
             "at the east wing"},
            {"frames": [1411, 1500], "s": [23.5, 25.0], "what": "rising, turning to the link block, tipping down; "
             "starting to move back between the wings"},
            {"frames": [1501, 1620], "s": [25.0, 27.0], "what": "accelerating pull-back out of the courtyard "
             "opening; slabs fade top-down, sign fades in"},
            {"frames": [1621, 1680], "s": [27.0, 28.0], "what": "deceleration into the final three-quarter view, "
             "slow residual drift"}]),
        ("route", {"waypoints": [list(w) for w in WAYPOINTS], "look_targets": path["targets"],
                   "speed_samples": path["knots"], "bell_amplitude_m_s": path["bell_amplitude_m_s"],
                   "flown_m": path["length_m"], "final_fit": path["final_fit"],
                   "blend": f"position {BLEND_POS} s, angles {BLEND_ROT} s (smootherstep from the 09.4 curves)",
                   "final_choice": "six low-res candidates (bearing 90-138 deg, elevation 12-24 deg) compared; "
                                   f"{FINAL['bearing_deg']:.0f} / {FINAL['elevation_deg']:.0f} deg shows the "
                                   "courtyard, both wings, the core and roof plant with the lower right free"}),
        ("presentation", OrderedDict([("slab_fade", slabs), ("ground", gr), ("signage", sg),
                                      ("restored_risers", rr), ("kept_hidden", list(KEEP_HIDDEN))])),
        ("checks", checks),
        ("known_limitations", [
            "Translucent slabs are a presentation veil: the slab under the services is shown at 22 % opacity in "
            "the final view; roof, L01 slab, columns and cores stay opaque.",
            "Revealed floors cast no sun shadows (approved L03 lighting kept); the ground has an unlit contact "
            "shade instead of cast shadows.",
            "Beams, facades, spandrels and foundations stay hidden (open-frame look); hangers to beams read as "
            "free rods at close range.",
            "The sign on the north face of the roof core is a linked copy of the south-face sign text "
            "(presentation only).",
            "The L02-L06 riser bracket object stays hidden (stray-looking parts across the building, removed in "
            "09.3 REV2 at the client's request)."]),
        ("open_items_carried", OrderedDict([
            ("stage_03_3", {"trapeze_support_pairs_intersecting": 24, "proposed_openings": 28, "anchor_details": 96}),
            ("stage_04_openings", 18), ("stage_05_openings", 2), ("stage_06_openings", 19),
            ("note", "Visualization model only - not for construction, not certified.")])),
        ("build_s", round(time.time() - t0, 1))])
    os.makedirs(rep_dir, exist_ok=True)
    with open(os.path.join(rep_dir, TXT_J), "w", encoding="utf-8") as fh:
        fh.write(json.dumps(J, indent=1, ensure_ascii=False, default=float))
    print("Stage 09.5: checks", json.dumps({k: checks[k] for k in ("keys_1_to_1230_unchanged", "camera_motion",
                                                                   "camera_clearance", "final_framing")},
                                           default=float))
    sc["HBC_S95_ANIMATION"] = f"frames {F0}-{F1} at {FPS} fps: courtyard exit, rise, pull-back, final view"
    sc.frame_set(1)
    if a["save"]:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out, copy=True, compress=True)
    print(f"Stage 09.5: saved {out if a['save'] else '(no save)'} ({time.time() - t0:.1f} s)")


# =============================================================================
# 5. LOCAL PREVIEW (render of the saved file, nothing saved)
# =============================================================================
def gray_small(png):
    r = subprocess.run([shutil.which("ffmpeg"), "-v", "error", "-i", png, "-vf", "scale=192:108,format=gray", "-f",
                        "rawvideo", "-"], check=True, capture_output=True)
    return np.frombuffer(r.stdout, np.uint8).reshape(108, 192)


def blank_fraction(seq, frames, bg):
    """Share of the frame within 3 grey levels of the plain background (empty composition)."""
    return [round(float((np.abs(gray_small(seq % f).astype(int) - bg) <= 3).mean()), 3) for f in frames]


def contact_sheet(seq, out_png):
    """0.25 s tiles 20.00-27.75 s plus frame 1680 (27.98 s, labelled 28.00), 11 x 3."""
    start, n0, nl = 1, 1201 - 1, F1 - 1
    lab = ("drawtext=fontfile='C\\:/Windows/Fonts/arialbd.ttf':text='%{eif\\:floor(20+n/4)\\:d}.%{eif\\:mod(n\\,4)*25"
           "\\:d\\:2} s':x=8:y=8:fontsize=16:fontcolor=white:box=1:boxcolor=0x161b21@0.85:boxborderw=4")
    sel = f"select='between(n\\,{n0}\\,{nl})*(not(mod(n-{n0}\\,15))+eq(n\\,{nl}))'"
    s94.ff("-framerate", str(FPS), "-start_number", str(start), "-i", seq, "-vf",
           f"{sel},scale=320:180,{lab},tile=11x3:padding=4:margin=4:color=0x8c9399", "-frames:v", "1", out_png)


def route_image(sc, out):
    """Top-down Workbench view of the whole building with the camera route (09.4 tail grey, 09.5 red, 1 s ticks)."""
    cam = bpy.data.objects[CAM]
    fr = np.arange(1171, F1 + 1)
    loc, _rot = series(cam, fr)
    z = 52.0
    mats = {}
    for nm, col in (("S95_ROUTE_PREV", (0.45, 0.47, 0.5, 1)), ("S95_ROUTE", (0.86, 0.10, 0.12, 1)),
                    ("S95_TXT", (0.07, 0.08, 0.1, 1))):
        m = bpy.data.materials.new(nm)
        m.diffuse_color = col
        mats[nm] = m
    for nm, sel in (("S95_ROUTE_PREV", fr <= F_KEEP), ("S95_ROUTE", fr >= F_KEEP)):
        cu = bpy.data.curves.new(nm, "CURVE")
        cu.dimensions, cu.bevel_depth = "3D", 0.45
        sp = cu.splines.new("POLY")
        pts = loc[sel]
        sp.points.add(len(pts) - 1)
        for i, p in enumerate(pts):
            sp.points[i].co = (p[0], p[1], z, 1.0)
        ob = bpy.data.objects.new(nm, cu)
        ob.data.materials.append(mats[nm])
        sc.collection.objects.link(ob)
    for s in range(20, 29):
        f = min(int(s * FPS) + 1, F1)
        p = loc[int(np.where(fr == f)[0][0])]
        bpy.ops.mesh.primitive_cylinder_add(radius=1.1, depth=0.1, location=(p[0], p[1], z + 0.5))
        dot = bpy.context.active_object
        dot.data.materials.append(mats["S95_ROUTE"])
        tc = bpy.data.curves.new(f"S95_T{s}", "FONT")
        tc.body, tc.size = f"{s} s  z {p[2]:.0f} m", 2.6
        t = bpy.data.objects.new(f"S95_T{s}", tc)
        t.location = (p[0] + 1.6, p[1] + 1.2, z + 0.6)
        t.rotation_euler = (0.0, 0.0, -math.pi / 2)
        t.data.materials.append(mats["S95_TXT"])
        sc.collection.objects.link(t)
    cd = bpy.data.cameras.new("S95_TOP")
    cd.type, cd.ortho_scale, cd.clip_end = "ORTHO", 165.0, 1000.0
    top = bpy.data.objects.new("S95_TOP", cd)
    top.location, top.rotation_euler = (18.0, 80.0, 200.0), (0.0, 0.0, -math.pi / 2)
    sc.collection.objects.link(top)
    sc.camera = top
    for mk in sc.timeline_markers:
        mk.camera = None
    sc.render.engine = "BLENDER_WORKBENCH"
    sh = sc.display.shading
    sh.light, sh.color_type, sh.show_shadows, sh.show_cavity = "STUDIO", "MATERIAL", False, True
    sc.render.film_transparent = False
    sc.frame_set(F1)
    sc.render.filepath = os.path.join(out, ROUTE_PNG)
    bpy.ops.render.render(write_still=True)
    return ROUTE_PNG


def render(argv):
    sc = bpy.context.scene
    if bpy.data.node_groups.get("S95_SLAB_FADE") is None:
        raise RuntimeError("Stage 09.5 file expected.")
    out = os.path.abspath(argv[argv.index("--render") + 1])
    samples = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 32
    os.makedirs(out, exist_ok=True)
    s92.engine_setup(sc, samples)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = *RES, 100
    log = {"engine": "EEVEE", "samples": samples, "resolution": list(RES), "fps": FPS}
    prev = os.path.abspath(argv[argv.index("--prev-frames") + 1]) if "--prev-frames" in argv else \
        os.path.abspath(os.path.join(os.path.dirname(bpy.data.filepath), PREV_FRAMES))
    if "--stills-only" in argv:
        sc.render.resolution_percentage, sc.eevee.taa_render_samples = 50, 16
        for f in argv[argv.index("--stills-only") + 1:]:
            if not f.isdigit():
                break
            sc.frame_set(int(f))
            sc.render.filepath = os.path.join(out, f"probe_f{int(f):04d}.png")
            bpy.ops.render.render(write_still=True)
        return
    if "--draft" in argv:
        fa, fb = (int(argv[argv.index("--frames") + 1]), int(argv[argv.index("--frames") + 2])) \
            if "--frames" in argv else (1201, F1)
        ddir = os.path.join(out, "draft_960x540")
        os.makedirs(ddir, exist_ok=True)
        sc.render.resolution_percentage, sc.eevee.taa_render_samples = 50, 16
        sc.frame_start, sc.frame_end = fa, fb
        sc.render.filepath = os.path.join(ddir, "f_####")
        t = time.time()
        bpy.ops.render.render(animation=True)
        log.update({"draft_frames": [fa, fb], "draft_render_s": round(time.time() - t, 1), "draft_samples": 16})
        seq = os.path.join(ddir, "f_%04d.png")
        s94.ff("-framerate", str(FPS), "-start_number", str(fa), "-i", seq, "-c:v", "libx264", "-crf", "18",
               "-pix_fmt", "yuv420p", os.path.join(out, f"HBC_S95_draft_f{fa}-{fb}_960x540.mp4"))
        print("Stage 09.5 draft:", json.dumps(log))
        return
    fdir = os.path.join(out, "frames_1920x1080")
    os.makedirs(fdir, exist_ok=True)
    sc.render.use_overwrite = "--overwrite" in argv
    sc.frame_set(F_KEEP)                     # 1-1230 reused from the approved renders; 1230 re-rendered as a check
    chk = os.path.join(out, "check_f1230_from_0905.png")
    sc.render.filepath = chk
    bpy.ops.render.render(write_still=True)
    log["f1230_psnr_vs_0904"] = s94.psnr(chk, os.path.join(prev, f"f_{F_KEEP:04d}.png"), out)
    sc.frame_start, sc.frame_end = F0, F1
    sc.render.filepath = os.path.join(fdir, "f_####")
    t = time.time()
    bpy.ops.render.render(animation=True)
    log.update({"frames": [F0, F1], "render_s": round(time.time() - t, 1)})
    log["s_per_frame"] = round(log["render_s"] / (F1 - F0 + 1), 3)
    adir = os.path.join(out, "frames_all_1920x1080")
    os.makedirs(adir, exist_ok=True)
    for f in range(1, F1 + 1):
        dst = os.path.join(adir, f"f_{f:04d}.png")
        if f > F_KEEP and os.path.exists(dst):
            os.remove(dst)
        if not os.path.exists(dst):
            srcp = os.path.join(prev if f <= F_KEEP else fdir, f"f_{f:04d}.png")
            try:
                os.link(srcp, dst)
            except OSError:
                shutil.copyfile(srcp, dst)
    seq = os.path.join(adir, "f_%04d.png")
    t = time.time()
    s94.ff("-framerate", str(FPS), "-i", seq, "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt",
           "yuv420p", "-r", str(FPS), "-movflags", "+faststart", os.path.join(out, MP4))
    s94.ff("-framerate", str(FPS), "-start_number", "1201", "-i", seq, "-frames:v", str(F1 - 1201 + 1), "-c:v",
           "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
           os.path.join(out, REVEAL_MP4))
    log.update({"encode_s": round(time.time() - t, 1), "mp4": MP4,
                "mp4_frames_duration": s94.probe_frames(os.path.join(out, MP4)), "reveal_mp4": REVEAL_MP4,
                "reveal_frames_duration": s94.probe_frames(os.path.join(out, REVEAL_MP4))})
    stl = {}
    for s in STILL_S:
        f = min(int(round(s * FPS)) + 1, F1)
        name = f"HBC_S95_still_{s:02d}s_f{f:04d}.png"
        shutil.copyfile(seq % f, os.path.join(out, name))
        stl[name] = {"frame": f, "seconds": round((f - 1) / FPS, 3)}
    log["stills"] = stl
    shutil.copyfile(seq % F1, os.path.join(out, FINAL_PNG))
    fu, fv = FINAL["free_lower_right"]
    s94.ff("-i", seq % F1, "-vf", f"drawbox=x={int(fu * RES[0])}:y={int((1 - fv) * RES[1])}:w={int((1 - fu) * RES[0])}"
           f":h={int(fv * RES[1])}:color=0xd0202a@0.9:t=4", os.path.join(out, FINAL_GUIDE))
    contact_sheet(seq, os.path.join(out, CONTACT))
    log["contact_sheet"] = {"file": CONTACT, "interval_s": 0.25, "tiles": 33,
                            "note": "32 tiles 20.00-27.75 s plus the last frame 1680 (27.98 s, labelled 28.00)"}
    clips = {}
    for name, a, b in CLIPS:
        clips[name] = s94.quarter(seq, a, b, out, f"HBC_S95_{name}_f{a}-{b}")
    log["clips"] = clips
    bg = int(np.median(gray_small(seq % F1)[:6, :]))
    ex = list(range(1240, 1300, 4))
    log["empty_frame_share"] = {"background_grey": bg, "frames": ex,
                                "stage_09_4": blank_fraction(os.path.join(prev, "f_%04d.png"), ex, bg),
                                "stage_09_5": blank_fraction(seq, ex, bg)}
    log["frame_difference"] = s93.frame_diff(os.path.join(out, MP4), os.path.join(out, "frame_diff_yavg.txt"))
    log["route_image"] = route_image(sc, out)
    rep = os.path.join(HERE, REPORT_DIR, TXT_J)
    if os.path.isfile(rep):
        with open(rep, encoding="utf-8") as fh:
            J = json.load(fh, object_pairs_hook=OrderedDict)
        J["preview"] = {**log, "output_dir": os.path.basename(out)}
        with open(rep, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(J, indent=1, ensure_ascii=False))
    print("Stage 09.5 preview:", json.dumps(log))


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
