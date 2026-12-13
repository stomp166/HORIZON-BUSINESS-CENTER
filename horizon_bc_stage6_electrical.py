"""
HORIZON BUSINESS CENTER - STAGE 06 - ELECTRICAL AND CABLE TRAYS (visualization model)
====================================================================================
AI-assisted conceptual BIM/MEP visualization for a 40-second presentation.
NOT construction documentation and NOT an electrical design: no load, cable or voltage-drop
calculation; containment sizes, board positions and the lighting layout are indicative. Not certified.

Continues HORIZON_BC_STAGE_05.blend. Nothing of Stages 01-05 is edited: new objects carry
HBC_Stage = 6 and live under ELECTRICAL_SYSTEMS. Reuses the Stage 04 geometry kernel and the
Stage 05 obstacle hooks (hidden objects placed from loc/rot/scale, not the stale matrix_world).

Run (Blender 5.3.1, background, no render):
    blender -b HORIZON_BC_STAGE_05.blend -P horizon_bc_stage6_electrical.py --
            --out <dir>/HORIZON_BC_STAGE_06.blend [--reports <dir>] [--no-save]

Layout (one colour for all electrical containment: signal yellow)
* L01 east link: main LV switchboard (proposal) and a busbar trunking run into the core ELEC riser.
* Core ELEC riser: rising busbar with tap-off units, vertical cable ladder, one floor distribution
  board per level. Core ICT riser: vertical cable ladder (LV / data).
* Every floor: 300x100 perforated trays from the ELEC riser through the east link, across the lift
  lobby ceiling to the west wing and along the Stage 3 reserved lanes RSV-EL-TRAY (x 7.5-7.9 and
  mirror) of both wings. Trays hop over crossing ducts / pipes; trapeze hangers to the slab.
* Recessed linear LED luminaires on a 2.8 m grid between the sprinkler rows (shared mesh).
"""

import importlib
import json
import math
import os
import sys
import time
from collections import Counter, OrderedDict, defaultdict

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
p5 = importlib.import_module("horizon_bc_stage5_fire_protection")
p4 = p5.p4
Geo = p4.Geo

# =============================================================================
# 0. CONFIGURATION
# =============================================================================
STAGE = 6
ROOT = "ELECTRICAL_SYSTEMS"
DEFAULT_OUT = "HORIZON_BC_STAGE_06.blend"
REPORT_DIR = "HBC_Stage6_Reports"
TXT_Q, TXT_E, TXT_R = "HBC_Electrical_Quantities.json", "HBC_Electrical_Elements.json", "HBC_Stage6_Report_UA.txt"
CAM_NAME = "CAM_ELEC_Review"
DISCLAIMER = ("AI-assisted conceptual visualization model - NOT for construction and not certified. "
              "No electrical design calculation; containment sizes, boards and lighting layout are indicative.")
YELLOW = (255, 196, 0)
EL_SYSTEMS = OrderedDict([
    ("ELP", ("Power Cable Containment", YELLOW, 0, "E-CABL-TRAY")),
    ("ELV", ("ICT / LV Cable Containment", YELLOW, 0, "E-CABL-LV")),
    ("EBB", ("LV Busbar Trunking", YELLOW, 0, "E-BUSW")),
    ("EDB", ("LV Switchboard and Distribution Boards", None, 0, "E-PANL")),
    ("ELT", ("Lighting", None, 0, "E-LITE")),
    ("ESUP", ("Electrical Supports", None, 0, "E-SUPP")),
    ("EBWO", ("Proposed Builder's Work (Stage 06)", None, 0, "S-BWO-PROP")),
])

TW, TH, T, HB = 0.30, 0.10, 0.004, 0.035     # tray width / side height / sheet / simplified cable fill
ZT_OFF = 0.235                               # tray bottom = beam soffit - 0.235 (inside RSV-EL-TRAY band)
HOP_M = 0.10                                 # clearance either side of a crossed service
SUP_STEP = 1.8
MX = 58.8
LANE_X, Y_LANE = 7.70, (9.0, 58.2)           # RSV-EL-TRAY x 7.5-7.9, quadrants y 9.0-27.9 (+ mirror)
LANE_DX = (0.0, -0.25, 0.25, -0.45)
W1_X, W1_Y0 = 32.70, 24.86                   # tray start beside the ELEC riser ladder
YE_CAND = (27.10, 27.40)                     # east feed (north of the ELEC riser door)
JX_CAND = (34.00, 34.30)                     # junction in the east link
YW_CAND = (33.13, 34.30, 34.65, 32.55)       # west feed across the lift lobby (L01/L02 columns 0.70 m)
WALL_E, WALL_W = (33.45, 33.75), (25.05, 25.35)
LADDER_E = (32.45, 32.95, 24.70, 1)          # rails x0, x1, wall face y, direction
LADDER_I = (25.70, 26.10, 42.50, -1)
BUS = (32.00, 32.14, 25.00, 25.22)           # rising busbar footprint (partition face x 31.95)
DB_BOX = (31.96, 32.21, 25.55, 26.55)
MSB_X0, MSB_Y = 34.60, (26.30, 27.10)
BUSDUCT = [(34.95, 26.70, 2.30), (34.95, 26.70, 2.67), (32.07, 26.70, 2.67), (32.07, 25.11, 2.67)]
BUS_TOP = 22.70

LUM_QUAD = ([(x, y) for y in (2.8, 5.6) for x in (2.8, 5.6)] + [(2.8, 8.4), (5.6, 8.4), (11.2, 8.4), (14.0, 8.4)]
            + [(x, y) for y in (11.2, 14.0, 16.8, 19.6, 22.4, 25.2) for x in (2.8, 5.6, 8.4, 11.2, 14.0)])
LUM_SIDE = [(x, y) for y in (28.0, 30.8, 33.6, 36.4, 39.2) for x in (2.8, 5.6, 8.4, 11.2, 14.0, 19.6, 22.4)]
LUM_SHIFT = [(0, 0), (0, 0.35), (0, -0.35), (0, 0.7), (0, -0.7), (0.35, 0), (-0.35, 0), (0, 1.0), (0, -1.0)]
QUADS, SIDES = p5.QUADS, p5.SIDES


def install_hooks():
    p5.install_hooks()
    p4.PREV_ROOTS["FIRE_PROTECTION_SYSTEMS"] = "FP"
    for k, v in EL_SYSTEMS.items():
        p4.SYSTEMS[k] = v


class Site(p5.Site):
    def lv(self, code):
        d = super().lv(code)
        d["bs"] = d["zn"] - 0.70
        d["zt"] = d["bs"] - ZT_OFF
        return d


class Obstacles(p5.Obstacles):
    def hits(self, geo, allow=()):
        """All obstacles intersecting geo; contacts lying inside an allowed (proposed opening) box are ignored."""
        bb = geo.bbox()
        self.tests += 1
        cand = [self.obs[i] for i in self.gh.query(bb) if p4.aabb_hit(self.obs[i]["bb"], bb)]
        if not cand:
            return []
        tb = BVHTree.FromPolygons(geo.v, geo.f)
        out = []
        for o in cand:
            if o["bvh"] is None:
                vs, tris = p4.mesh_world(bpy.data.objects[o["name"]])
                o["bvh"] = BVHTree.FromPolygons(vs, tris) if tris else False
            if not o["bvh"]:
                continue
            pairs = tb.overlap(o["bvh"])
            if not pairs:
                continue
            if allow and all(any(all(p4.inside(geo.v[i], bx, p4.BWO_TOL) for i in geo.f[a]) for bx in allow)
                             for a in {a for a, _ in pairs}):
                continue
            out.append(o)
        return out


# =============================================================================
# 1. TRAY GEOMETRY (U-channel with simplified cable fill; corners, tees, end plates)
# =============================================================================
def tray_seg(g, a, b, w=TW, step=None):
    a, b = Vector(a), Vector(b)
    L = (b - a).length
    if L < 1e-4:
        return
    d = (b - a) / L
    lat = d.cross(Vector((0, 0, 1)))
    lat = lat.normalized() if lat.length > 1e-6 else Vector((1, 0, 0))
    up = lat.cross(d).normalized()
    n = max(1, math.ceil(L / step - 1e-9)) if step else 1
    hl = L / n / 2
    for k in range(n):
        c = a + d * (L * (k + 0.5) / n)
        g.obox(c + up * (T / 2), d, lat, hl, w / 2, T / 2, "TRAY")
        for s in (-1, 1):
            g.obox(c + lat * (s * (w / 2 - T / 2)) + up * (TH / 2), d, lat, hl, T / 2, TH / 2, "TRAY")
        g.obox(c + up * (T + HB / 2), d, lat, hl, w / 2 - 0.025, HB / 2, "CABLE")


def square_piece(g, c, walls, w=TW):
    x, y, z = c
    g.box(x - w / 2, x + w / 2, y - w / 2, y + w / 2, z, z + T, "TRAY_FIT")
    g.box(x - w / 2 + 0.025, x + w / 2 - 0.025, y - w / 2 + 0.025, y + w / 2 - 0.025, z + T, z + T + HB, "CABLE")
    for dv in walls:
        cx, cy = x + dv.x * (w / 2 - T / 2), y + dv.y * (w / 2 - T / 2)
        hx = T / 2 if abs(dv.x) > 0.5 else w / 2
        hy = T / 2 if abs(dv.y) > 0.5 else w / 2
        g.box(cx - hx, cx + hx, cy - hy, cy + hy, z, z + TH, "TRAY_FIT")


def end_plate(g, p, d, w=TW):
    lat = Vector((-d.y, d.x, 0))
    g.obox(Vector(p) + Vector((0, 0, TH / 2)), d, lat, T / 2, w / 2, TH / 2, "TRAY_FIT")


def horiz(a, b):
    return abs(a.z - b.z) < 1e-6


def is_corner(p0, p1, p2):
    if not (horiz(p0, p1) and horiz(p1, p2)):
        return False
    return abs((p1 - p0).normalized().dot((p2 - p1).normalized())) < 0.5


def tray_geo(path, caps=(True, True), step=None):
    P = [Vector(p) for p in path]
    g, n, corners = Geo(), len(P), 0
    for i in range(n - 1):
        a, b = P[i].copy(), P[i + 1].copy()
        d = (b - a).normalized()
        if i > 0 and is_corner(P[i - 1], P[i], P[i + 1]):
            a += d * (TW / 2)
        if i < n - 2 and is_corner(P[i], P[i + 1], P[i + 2]):
            b -= d * (TW / 2)
        tray_seg(g, a, b, step=step)
    for i in range(1, n - 1):
        if is_corner(P[i - 1], P[i], P[i + 1]):
            square_piece(g, P[i], ((P[i] - P[i + 1]).normalized(), (P[i] - P[i - 1]).normalized()))
            corners += 1
    if caps[0]:
        end_plate(g, P[0], (P[1] - P[0]).normalized())
    if caps[1]:
        end_plate(g, P[-1], (P[-1] - P[-2]).normalized())
    return g, corners


# =============================================================================
# 2. TRAY ROUTER (hop over crossing services, otherwise report the blocking object)
# =============================================================================
def seg_info(pts):
    out = []
    for i in range(len(pts) - 1):
        a, b = Vector(pts[i]), Vector(pts[i + 1])
        L = (b - a).length
        d = (b - a) / L
        out.append((a, b, L, d, 0 if abs(d.x) > 0.5 else 1, 0.35 if i > 0 else 0.15,
                    0.35 if i < len(pts) - 2 else 0.15))
    return out


def hop_path(pts, hops):
    out = [Vector(pts[0])]
    for i, (a, b, _, d, _, _, _) in enumerate(seg_info(pts)):
        for t0, t1, zc in hops.get(i, []):
            dz = zc - a.z
            for t, z in ((t0 - HOP_M - dz, a.z), (t0 - HOP_M, zc), (t1 + HOP_M, zc), (t1 + HOP_M + dz, a.z)):
                p = a + d * t
                out.append(Vector((p.x, p.y, z)))
        out.append(b.copy())
    return out


def add_hop(hops, i, hop, si):
    a, _, L, _, _, m0, m1 = si
    merged = []
    for h in sorted([*hops.get(i, []), hop]):
        if merged:
            p = merged[-1]
            if h[0] - HOP_M - (h[2] - a.z) < p[1] + HOP_M + (p[2] - a.z) + 0.3:
                merged[-1] = (p[0], max(p[1], h[1]), max(p[2], h[2]))
                continue
        merged.append(h)
    for t0, t1, zc in merged:
        if t0 - HOP_M - (zc - a.z) < m0 or t1 + HOP_M + (zc - a.z) > L - m1:
            return False
    hops[i] = merged
    return True


def route_tray(obs, pts, lv, caps=(True, True), step=None, allow=()):
    hops, S = {}, seg_info(pts)
    for _ in range(14):
        path = hop_path(pts, hops)
        hits = obs.hits(tray_geo(path, caps, step)[0], allow)
        if not hits:
            return path, hops, []
        progress = False
        for o in hits:
            bb = o["bb"]
            if bb[5] > lv["ss"] - TH - 0.08:
                continue
            for i, (a, b, L, d, k, _, _) in enumerate(S):
                if not (bb[0] < max(a.x, b.x) + TW / 2 and bb[3] > min(a.x, b.x) - TW / 2
                        and bb[1] < max(a.y, b.y) + TW / 2 and bb[4] > min(a.y, b.y) - TW / 2):
                    continue
                if bb[2] > a.z + TH + 0.02 or bb[5] < a.z - 0.01:
                    continue
                s0, s1 = (bb[k] - a[k]) * d[k], (bb[k + 3] - a[k]) * d[k]
                hop = (max(0.0, min(s0, s1)), min(L, max(s0, s1)), round(bb[5] + 0.03, 4))
                if any(h[0] <= hop[0] + 1e-6 and h[1] >= hop[1] - 1e-6 and h[2] >= hop[2] - 1e-6
                       for h in hops.get(i, [])):
                    break
                progress |= add_hop(hops, i, hop, S[i])
                break
        if not progress:
            return path, hops, hits
    path = hop_path(pts, hops)
    return path, hops, obs.hits(tray_geo(path, caps, step)[0], allow)


def n_hops(hops):
    return sum(len(v) for v in hops.values())


def choose(cands, fn, prefer_order=False):
    best = None
    for idx, c in enumerate(cands):
        r = fn(c)
        score = (len(r[2]), idx) if prefer_order else (len(r[2]), n_hops(r[1]), idx)
        if best is None or score < best[0]:
            best = (score, c, r)
        if score[0] == 0 and (prefer_order or score[1] == 0):
            break
    return best[1], best[2]


def hop_zones(path, axis):
    """Axis ranges (incl. ramps) where the tray leaves its base level."""
    z0, out, cur = path[0].z, [], None
    for q, p in zip(path, path[1:], strict=False):
        if abs(p.z - z0) > 1e-6 and cur is None:
            cur = [q[axis], p[axis]]
        elif cur is not None:
            cur[1] = p[axis]
            if abs(p.z - z0) < 1e-6:
                out.append((min(cur), max(cur)))
                cur = None
    return out


def split_lane(path, y0, y1):
    """Monotonic-y lane path -> south part (to y0) and north part (from y1)."""
    s = [p for p in path if p.y < y0 - 1e-6] + [Vector((path[0].x, y0, path[0].z))]
    n = [Vector((path[0].x, y1, path[0].z))] + [p for p in path if p.y > y1 + 1e-6]
    return s, n


def path_len(path):
    return sum((Vector(b) - Vector(a)).length for a, b in zip(path, path[1:], strict=False))


# =============================================================================
# 3. ELEMENT BUILDERS
# =============================================================================
def add_run(pl, st, path, code, name, links, caps=(True, True), step=None, zone="CORE"):
    g, corners = tray_geo(path, caps, step)
    hz = hop_zones(path, 0) if abs(path[-1].x - path[0].x) > abs(path[-1].y - path[0].y) else hop_zones(path, 1)
    nh = sum(1 for i in range(1, len(path)) if abs(path[i].z - path[0].z) > 1e-6
             and abs(path[i - 1].z - path[0].z) < 1e-6)
    el = pl.add("Cable Tray Run (Perforated 300x100)", "Cable Tray", "ELP", g, zone, (False, False), "TRAY",
                "300 x 100 mm perforated, hot-dip galvanised, yellow", None, path_len(path), links=links,
                phase="CONTAINMENT", level=code,
                extra={"corners": corners, "hops": nh, "riser_bends_45": 4 * nh, "end_plates": sum(caps),
                       "run": name, "hop_zones": [[round(a, 2), round(b, 2)] for a, b in hz]},
                path=[tuple(p) for p in path])
    st["runs"].append(el)
    return el


def add_tee(pl, c, walls, code, links, zone):
    g = Geo()
    square_piece(g, c, walls)
    pl.add("Cable Tray Tee 300", "Cable Tray Fitting", "ELP", g, zone, (False, False), "TRAY", "300 x 100 mm",
           links=links, phase="CONTAINMENT", level=code)


def trapeze_geo(p, d, lv):
    g, p = Geo(), Vector(p)
    lat = Vector((-d.y, d.x, 0))
    g.obox(p + Vector((0, 0, -0.0205)), d, lat, 0.0205, TW / 2 + 0.07, 0.0205, "SUP")
    for s in (-1, 1):
        q = p + lat * (s * (TW / 2 + 0.04))
        g.cyl((q.x, q.y, p.z - 0.041), (q.x, q.y, lv["ss"] - 0.012), 0.005, "SUP_DARK", seg=6)
        g.box(q.x - 0.03, q.x + 0.03, q.y - 0.03, q.y + 0.03, lv["ss"] - 0.012, lv["ss"] - 0.002, "SUP")
    return g


def tray_supports(pl, obs, st, path, lv, net, avoid=()):
    for a, b in zip(path, path[1:], strict=False):
        if not horiz(a, b):
            continue
        L = (b - a).length
        if L < 0.9:
            continue
        d = (b - a) / L
        n = max(1, round((L - 0.9) / SUP_STEP) + 1)
        for j in range(n):
            t = 0.45 + (L - 0.9) * (j / (n - 1) if n > 1 else 0.5)
            for s in (0.0, 0.3, -0.3, 0.6, -0.6):
                tt = t + s
                p = a + d * tt
                if not (0.3 <= tt <= L - 0.3) or any((p.xy - Vector(q)).length < 0.5 for q in avoid):
                    continue
                g = trapeze_geo(p, d, lv)
                if not obs.hits(g):
                    pl.add("Cable Tray Trapeze Hanger (2 x M10 + 41x41)", "Cable Tray Support", "ESUP", g, "CORE",
                           (False, False), "SUP", links=(net,), phase="SUPPORTS", level=lv["code"])
                    st["supports"] += 1
                    break
            else:
                st["supports_skipped"] += 1


def bwo_box(axis, wall, c, lv, code, st, purpose, pl, host):
    z0, z1 = lv["zt"] - 0.05, lv["zt"] + TH + 0.05
    if axis == "x":
        bx = [wall[0] - 0.05, c - TW / 2 - 0.05, z0, wall[1] + 0.05, c + TW / 2 + 0.05, z1]
    else:
        bx = [c - TW / 2 - 0.05, wall[0] - 0.05, z0, c + TW / 2 + 0.05, wall[1] + 0.05, z1]
    g = Geo()
    g.box(bx[0], bx[3], bx[1], bx[4], bx[2], bx[5], "BWO")
    pl.add("Proposed Opening - Core Wall (Cable Tray)", "Builder's Work (Proposed)", "EBWO", g, "CORE",
           (False, False), "BWO", f"{bx[3] - bx[0]:.2f} x {bx[4] - bx[1]:.2f} x {bx[5] - bx[2]:.2f} m",
           extra={"purpose": purpose, "host": host, "status": "proposed, awaiting approval"}, phase="COORDINATION",
           level=code)
    return bx


def build_floor_trays(pl, obs, site, code, st):
    lv = site.lv(code)
    z = lv["zt"]
    lanes = {}
    for side, x0 in (("W", LANE_X), ("E", MX - LANE_X)):
        def lane(dx, x0=x0):
            return route_tray(obs, [(x0 + dx, Y_LANE[0], z), (x0 + dx, Y_LANE[1], z)], lv)
        dx, r = choose(LANE_DX, lane, prefer_order=True)
        lanes[side] = (x0 + dx, r)
        st["decisions"].append({"level": code, "item": f"{side} wing lane x", "value": round(x0 + dx, 3),
                                "hops": n_hops(r[1]), "clash_free": not r[2],
                                "first_hit": r[2][0]["name"] if r[2] else None})
    xw, xe = lanes["W"][0], lanes["E"][0]
    hz_w, hz_e = hop_zones(lanes["W"][1][0], 1), hop_zones(lanes["E"][1][0], 1)

    def free_of(y, zones):
        return all(not (lo - TW < y < hi + TW) for lo, hi in zones)

    def east(c):
        ye, jx = c
        allow = [[WALL_E[0] - 0.05, ye - TW / 2 - 0.05, z - 0.05, WALL_E[1] + 0.05, ye + TW / 2 + 0.05,
                  z + TH + 0.05]]
        r1 = route_tray(obs, [(W1_X, W1_Y0, z), (W1_X, ye, z), (jx - TW / 2, ye, z)], lv, (True, False), 0.25, allow)
        r2 = route_tray(obs, [(jx + TW / 2, ye, z), (xe - TW / 2, ye, z)], lv, (False, False))
        tee = [] if free_of(ye, hz_e) else [{"name": "lane hop at tee"}]
        return r2[0], r2[1], r1[2] + r2[2] + tee, r1
    (ye, jx), re = choose([(y, j) for y in YE_CAND for j in JX_CAND], east)
    st["decisions"].append({"level": code, "item": "east feed (y, junction x)", "value": [ye, jx],
                            "hops": n_hops(re[1]), "clash_free": not re[2],
                            "first_hit": re[2][0]["name"] if re[2] else None})

    def west(yw):
        allow = [[WALL_E[0] - 0.05, yw - TW / 2 - 0.05, z - 0.05, WALL_E[1] + 0.05, yw + TW / 2 + 0.05, z + TH + 0.05],
                 [WALL_W[0] - 0.05, yw - TW / 2 - 0.05, z - 0.05, WALL_W[1] + 0.05, yw + TW / 2 + 0.05, z + TH + 0.05]]
        r = route_tray(obs, [(jx, ye + TW / 2, z), (jx, yw, z), (xw + TW / 2, yw, z)], lv, (False, False), 0.25,
                       allow)
        return r[0], r[1], r[2] + ([] if free_of(yw, hz_w) else [{"name": "lane hop at tee"}])
    yw, rw = choose(YW_CAND, west)
    st["decisions"].append({"level": code, "item": "west feed across lift lobby (y)", "value": yw,
                            "hops": n_hops(rw[1]), "clash_free": not rw[2],
                            "first_hit": rw[2][0]["name"] if rw[2] else None})
    # elements (runs meeting at a tee / joint share a junction net: contact there is a connection, not a clash)
    n = {k: f"ELP-{code}-{k}" for k in ("W1", "E1", "W2A", "W2B", "J", "JW2", "TW", "TE", "LW-S", "LW-N", "LE-S",
                                        "LE-N")}
    xm = 0.5 * (WALL_W[1] + WALL_E[0])                       # lobby centre: one core wall per run element
    w2a = [p for p in rw[0] if p.x > xm + 1e-6] + [Vector((xm, yw, z))]
    w2b = [Vector((xm, yw, z))] + [p for p in rw[0] if p.x < xm - 1e-6]
    add_run(pl, st, re[3][0], code, "ELEC riser to east link", (n["W1"], n["J"]), (True, False), 0.25)
    add_run(pl, st, re[0], code, "east link to east wing", (n["E1"], n["J"], n["TE"]), (False, False), zone="E")
    add_run(pl, st, w2a, code, "east link to lift lobby", (n["W2A"], n["J"], n["JW2"]), (False, False), 0.25)
    add_run(pl, st, w2b, code, "lift lobby to west wing", (n["W2B"], n["JW2"], n["TW"]), (False, False), 0.25,
            zone="W")
    add_tee(pl, (jx, ye, z), (Vector((0, -1, 0)),), code, (n["J"],), "CORE")
    for side, x, yt, wall in (("W", xw, yw, Vector((-1, 0, 0))), ("E", xe, ye, Vector((1, 0, 0)))):
        s_part, n_part = split_lane(lanes[side][1][0], yt - TW / 2, yt + TW / 2)
        ks, kn, kt = f"L{side}-S", f"L{side}-N", f"T{side}"
        add_run(pl, st, s_part, code, f"{side} wing lane south", (n[ks], n[kt]), (True, False), zone=side)
        add_run(pl, st, n_part, code, f"{side} wing lane north", (n[kn], n[kt]), (False, True), zone=side)
        add_tee(pl, (x, yt, z), (wall,), code, (n[kt],), side)
        tray_supports(pl, obs, st, s_part, lv, n[ks], [(x, yt)])
        tray_supports(pl, obs, st, n_part, lv, n[kn], [(x, yt)])
    tray_supports(pl, obs, st, re[3][0], lv, n["W1"], [(jx, ye)])
    tray_supports(pl, obs, st, re[0], lv, n["E1"], [(jx, ye), (xe, ye)])
    tray_supports(pl, obs, st, w2a, lv, n["W2A"], [(jx, ye)])
    tray_supports(pl, obs, st, w2b, lv, n["W2B"], [(xw, yw)])
    bwo_box("x", WALL_E, ye, lv, code, st, "300x100 tray ELEC riser -> east link", pl, "core east wall")
    bwo_box("x", WALL_E, yw, lv, code, st, "300x100 tray east link -> lift lobby", pl, "core east wall (lobby)")
    bwo_box("x", WALL_W, yw, lv, code, st, "300x100 tray lift lobby -> west link", pl, "core west wall (lobby)")
    for r in (re, rw, re[3], lanes["W"][1], lanes["E"][1]):
        for o in r[2]:
            st["route_hits"][o["name"]] += 1


# --------------------------------------------------------------------------- risers, boards, main LV
def ladder_geo(spec, z0, z1, cable=True):
    x0, x1, yw, sg = spec
    ya, yb = yw + sg * 0.03, yw + sg * 0.13
    g = Geo()
    for x in (x0, x1):
        g.box(x - 0.006, x + 0.006, ya, yb, z0, z1, "TRAY")
    z = z0 + 0.15
    while z < z1 - 0.05:
        g.box(x0 + 0.006, x1 - 0.006, (ya + yb) / 2 - 0.012, (ya + yb) / 2 + 0.012, z - 0.012, z + 0.012, "TRAY")
        z += 0.30
    if cable:
        yc = (ya + yb) / 2 + sg * 0.03
        g.box(x0 + 0.04, x1 - 0.04, yc - 0.022, yc + 0.022, z0, z1, "CABLE")
    return g


def riser_bracket_geo(spec, z):
    x0, x1, yw, sg = spec
    g = Geo()
    y0 = yw + sg * 0.003                     # 3 mm off the wall face (fixing not modelled)
    g.box(x0 - 0.05, x1 + 0.05, min(y0, yw + sg * 0.03), max(y0, yw + sg * 0.03), z - 0.02, z + 0.02, "SUP")
    for x in (x0 - 0.03, x1 + 0.03):
        g.box(x - 0.015, x + 0.015, min(y0, yw + sg * 0.13), max(y0, yw + sg * 0.13), z - 0.02, z + 0.02, "SUP")
    return g


def build_risers(pl, site):
    codes = [lv["code"] for lv in site.occ]
    for i, code in enumerate(codes):
        lv = site.lv(code)
        F, zn = lv["F"], lv["zn"]
        z0 = 0.15 if i == 0 else F
        z1 = zn if i < len(codes) - 1 else lv["ss"] - 0.30
        for sysc, spec, typ in (("ELP", LADDER_E, "Vertical Cable Ladder 500 (ELEC riser)"),
                                ("ELV", LADDER_I, "Vertical Cable Ladder 400 (ICT riser)")):
            pl.add(typ, "Cable Tray", sysc, ladder_geo(spec, z0, z1), "CORE", (False, False), "RISER",
                   typ.split("(")[0].strip()[-3:] + " mm ladder", length=z1 - z0, links=(f"{sysc}-RISER",),
                   phase="RISERS", level=code)
            pl.add("Riser Bracket (Channel)", "Cable Tray Support", "ESUP", riser_bracket_geo(spec, F + 1.2), "CORE",
                   (False, False), "RISER_SUP", links=(f"{sysc}-RISER",), phase="RISERS", level=code)
        # rising busbar
        b0 = BUSDUCT[-1][2] - 0.07 if i == 0 else F
        b1 = zn if i < len(codes) - 1 else BUS_TOP
        g = Geo()
        x0, x1, y0, y1 = BUS
        g.box(x0, x1, y0, y1, b0, b1, "BUS")
        g.box(x0 - 0.012, x1 + 0.012, y0 - 0.012, y1 + 0.012, b0 + 0.25, b0 + 0.31, "BUS_JOINT")
        if i == len(codes) - 1:
            g.box(x0 - 0.01, x1 + 0.01, y0 - 0.01, y1 + 0.01, b1, b1 + 0.05, "BUS_JOINT")
        pl.add("Rising Busbar Trunking 1600 A", "Busbar Trunking", "EBB", g, "CORE", (False, False), "RISER",
               "1600 A, 0.14 x 0.22 m", length=b1 - b0, links=("EBB-RISER",), phase="RISERS", level=code)
        zk = F + 1.0 if i else b0 + 0.62
        g = Geo()
        g.box(x0 + 0.02, x0 + 0.08, y0 - 0.03, y1 + 0.03, zk - 0.02, zk + 0.02, "SUP")
        g.box(x0 - 0.03, x0, y0 - 0.03, y1 + 0.03, zk - 0.02, zk + 0.02, "SUP")
        pl.add("Busbar Wall Bracket", "Cable Tray Support", "ESUP", g, "CORE", (False, False), "RISER_SUP",
               links=("EBB-RISER",), phase="RISERS", level=code)
        if i:   # tap-off units L02-L06 (L01 board fed directly from the main LV switchboard)
            g = Geo()
            g.box(x1, x1 + 0.20, y0 - 0.02, y1 + 0.02, F + 1.45, F + 1.95, "PANEL")
            g.box(x1 + 0.20, x1 + 0.205, y0 + 0.02, y1 - 0.02, F + 1.80, F + 1.88, "LABEL")
            pl.add("Busbar Tap-off Unit 250 A", "Electrical Equipment", "EBB", g, "CORE", (False, False), "DB",
                   "250 A", links=("EBB-RISER", f"EDB-{code}"), phase="DISTRIBUTION", level=code)
        pl.add("Floor Distribution Board (Lighting + Small Power)", "Electrical Equipment", "EDB", db_geo(F), "CORE",
               (False, False), "DB", "1.00 x 0.25 x 1.60 m", links=(f"EDB-{code}",), phase="DISTRIBUTION",
               level=code)


def db_geo(F):
    x0, x1, y0, y1 = DB_BOX
    z0, z1 = F + 0.40, F + 2.00
    ym = (y0 + y1) / 2
    g = Geo()
    g.box(x0, x1, y0, y1, z0, z1, "PANEL")
    g.box(x1, x1 + 0.006, y0 + 0.03, ym - 0.004, z0 + 0.03, z1 - 0.03, "PANEL")
    g.box(x1, x1 + 0.006, ym + 0.004, y1 - 0.03, z0 + 0.03, z1 - 0.03, "PANEL")
    g.box(x1 + 0.006, x1 + 0.009, y0 + 0.08, y1 - 0.08, z1 - 0.20, z1 - 0.12, "LABEL")
    for yh in (ym - 0.05, ym + 0.05):
        g.box(x1 + 0.006, x1 + 0.03, yh - 0.012, yh + 0.012, z0 + 0.70, z0 + 0.86, "PANEL_DK")
    g.box(x0 + 0.02, x1 - 0.02, y0 + 0.05, y1 - 0.05, z1, z1 + 0.06, "PANEL_DK")
    return g


def build_main_lv(pl):
    y0, y1 = MSB_Y
    g = Geo()
    for k in range(5):
        xa, xb = MSB_X0 + 0.8 * k + 0.004, MSB_X0 + 0.8 * (k + 1) - 0.004
        g.box(xa, xb, y0, y1, 0.003, 0.10, "PANEL_DK")
        g.box(xa, xb, y0, y1, 0.10, 2.20, "PANEL")
        g.box(xa + 0.04, xb - 0.04, y1, y1 + 0.006, 0.16, 2.14, "PANEL")
        for zm in (0.70, 1.10, 1.50):
            g.box(xa + 0.16, xb - 0.16, y1 + 0.006, y1 + 0.022, zm, zm + 0.24, "PANEL_DK")
        g.box(xa + 0.04, xb - 0.04, y1 + 0.006, y1 + 0.010, 1.92, 2.00, "LABEL")
    g.box(MSB_X0, MSB_X0 + 4.0, y0, y1, 2.20, 2.30, "PANEL_DK")
    pl.add("Main LV Switchboard (5 sections, Form 4)", "Electrical Equipment", "EDB", g, "E", (False, False), "MAIN",
           "4.0 x 0.8 x 2.3 m", links=("EBB-MAIN",), phase="MAIN_LV", level="L01",
           extra={"note": "proposed LV switchroom in the L01 east link; architect approval required"})
    g = Geo()
    P = [Vector(p) for p in BUSDUCT]
    for a, b in zip(P, P[1:], strict=False):
        d = (b - a).normalized()
        lat = d.cross(Vector((0, 0, 1)))
        lat = lat.normalized() if lat.length > 1e-6 else Vector((1, 0, 0))
        L = (b - a).length
        n = max(1, math.ceil(L / 0.25))
        for k in range(n):
            c = a + d * (L * (k + 0.5) / n)
            g.obox(c, d, lat, L / n / 2, 0.10, 0.07, "BUS")
    for p in P[1:]:
        g.box(p.x - 0.105, p.x + 0.105, p.y - 0.105, p.y + 0.105, p.z - 0.08, p.z + 0.08, "BUS_JOINT")
    pl.add("Busbar Trunking Run 1600 A (MSB to ELEC riser)", "Busbar Trunking", "EBB", g, "CORE", (False, False),
           "MAIN", "1600 A, 0.20 x 0.14 m", length=path_len(P), links=("EBB-MAIN", "EBB-RISER"), phase="MAIN_LV",
           level="L01")
    g = Geo()
    g.box(WALL_E[0] - 0.05, WALL_E[1] + 0.05, 26.70 - 0.15, 26.70 + 0.15, 2.67 - 0.12, 2.67 + 0.12, "BWO")
    pl.add("Proposed Opening - Core Wall (Busbar)", "Builder's Work (Proposed)", "EBWO", g, "CORE", (False, False),
           "BWO", "0.40 x 0.30 x 0.24 m", extra={"purpose": "busbar MSB -> ELEC riser, above the riser door",
                                                  "host": "core east wall", "status": "proposed, awaiting approval"},
           phase="COORDINATION", level="L01")


# --------------------------------------------------------------------------- luminaires
def lum_geo(x, y, ceil):
    g = Geo()
    g.box(x - 0.10, x + 0.10, y - 0.60, y + 0.60, ceil - 0.004, ceil + 0.05, "LUM")
    g.box(x - 0.08, x + 0.08, y - 0.58, y + 0.58, ceil - 0.007, ceil - 0.004, "LUM_E")
    return g


def build_lights(pl, obs, site, st):
    for lv0 in site.occ:
        lv = site.lv(lv0["code"])
        for groups, pts in ((QUADS, LUM_QUAD), (SIDES, LUM_SIDE)):
            for zone, mir in groups.items():
                for x, y in pts:
                    st["lum_planned"][lv["code"]] += 1
                    first = None
                    for dx, dy in LUM_SHIFT:
                        g = lum_geo(x + dx, y + dy, lv["ceil"])
                        h = obs.hit(g, mir)
                        if h is None:
                            pl.add("LED Linear Recessed Luminaire 1200 (35 W, 4000 K)", "Lighting Fixture", "ELT", g,
                                   zone, mir, "LIGHT", "1200 x 200 mm", phase="LIGHTING", level=lv["code"])
                            st["lum_placed"][lv["code"]] += 1
                            break
                        first = first or h
                    else:
                        st["lum_omitted_by"][first.split("_")[0] + "_" + first.split("_")[1] if "_" in first
                                             else first] += 1


# =============================================================================
# 4. MATERIALS, COLLECTIONS, OBJECTS, CAMERA
# =============================================================================
def build_materials():
    mk = p4.make_material
    M = {}
    for key, name, c, kw in (
            ("TRAY", "EL_Tray_Yellow", YELLOW, {"rough": 0.35, "metal": 0.35}),
            ("TRAY_FIT", "EL_Tray_Fitting", (232, 170, 0), {"rough": 0.35, "metal": 0.35}),
            ("CABLE", "EL_Cable_Fill", (38, 40, 44), {"rough": 0.6}),
            ("BUS", "EL_Busbar_Casing", (250, 206, 40), {"rough": 0.3, "metal": 0.45}),
            ("BUS_JOINT", "EL_Busbar_Joint", (60, 62, 66), {"rough": 0.4, "metal": 0.5}),
            ("PANEL", "EL_Panel_RAL7035", (203, 207, 203), {"rough": 0.45}),
            ("PANEL_DK", "EL_Panel_Dark", (45, 48, 52), {"rough": 0.5}),
            ("LABEL", "EL_Label_Yellow", YELLOW, {"rough": 0.4, "emit": 0.3}),
            ("LUM", "EL_Luminaire_Housing", (238, 238, 236), {"rough": 0.35}),
            ("LUM_E", "EL_Luminaire_Diffuser", (255, 246, 232), {"rough": 0.2, "emit": 4.0}),
            ("SUP", "EL_Support_Galvanised", (150, 154, 158), {"rough": 0.4, "metal": 0.6}),
            ("SUP_DARK", "EL_Support_Rod", (70, 72, 76), {"rough": 0.5, "metal": 0.5}),
            ("BWO", "EL_BuildersWork_Proposed", (240, 170, 40), {"rough": 0.6, "alpha": 0.30})):
        M[key] = mk(name, p4.srgb(*c), **kw)
    M["MK"] = mk("EL_Clash_Marker", (1.0, 0.03, 0.02), rough=0.5, emit=2.5)
    return M


COLL = OrderedDict([("MAIN", "EL_00_MAIN_LV_L01"), ("RISER", "EL_01_RISERS"), ("RISER_SUP", "EL_02_RISER_SUPPORTS")])
LEVEL_SUB = OrderedDict([("TRAY", "CABLE_TRAYS"), ("DB", "DISTRIBUTION"), ("LIGHT", "LIGHTING"),
                         ("SUP", "SUPPORTS")])
COLL_TAIL = OrderedDict([("BWO", "EL_93_BUILDERS_WORK_PROPOSED"), ("MK", "EL_94_CLASH_MARKERS"),
                         ("CAM", "EL_99_REVIEW_CAMERA")])


def build_collections(site):
    root = p4.coll_get(ROOT, bpy.context.scene.collection)
    C = {k: p4.coll_get(v, root) for k, v in COLL.items()}
    for lv in site.occ:
        lc = p4.coll_get(f"EL_{lv['code']}", root)
        for k, v in LEVEL_SUB.items():
            C[(lv["code"], k)] = p4.coll_get(f"EL_{lv['code']}_{v}", lc)
    for k, v in COLL_TAIL.items():
        C[k] = p4.coll_get(v, root)
    return C


def new_object(name, me, coll, origin, props):
    ob = bpy.data.objects.new(name, me)
    ob.location = origin
    coll.objects.link(ob)
    ob["HBC_Stage"] = STAGE
    for k, v in props.items():
        if v is not None:
            ob[k] = v
    return ob


def materialize(pl, C, M):
    meshes = {}
    for n, el in enumerate(pl.els, 1):
        el["id"] = f"{el['sys']}-{el['side']}-{el['level']}-{n:05d}"
        el["name"] = f"EL_{p4.camel(el['typ'])}_{el['id']}"
        coll = C[(el["level"], el["coll"])] if el["coll"] in LEVEL_SUB else C[el["coll"]]
        el["collection"] = coll.name
        o = p4.anchor_of(el["bb"])
        gk = p4.geo_key(el["geo"], o)
        me = meshes.get(gk) or meshes.setdefault(gk, p4.make_mesh(el["name"], el["geo"], M, o))
        new_object(el["name"], me, coll, o, {
            "BIM_ID": el["id"], "BIM_Category": el["cat"], "BIM_Type": el["typ"], "BIM_System": el["sys"],
            "BIM_SystemName": EL_SYSTEMS[el["sys"]][0], "BIM_Level": el["level"], "BIM_Zone": el["side"],
            "BIM_Size": el["size"] or None, "BIM_Length_m": el["length"] or None,
            "CAD_Layer": EL_SYSTEMS[el["sys"]][3], "BIM_Phase": el["phase"],
            "BIM_Note": "Proposed - awaiting approval" if el["cat"].startswith("Builder") else None})
    return len(meshes)


def add_markers(pl, clash, C, M):
    by_id = {el["id"]: el for el in pl.els}
    ids = [r["element"] for r in clash["existing"]] + [r["a"] for r in clash["internal"]]
    for n, i in enumerate(ids, 1):
        bb = by_id[i]["bb"]
        g = Geo()
        g.box(bb[0] - 0.05, bb[3] + 0.05, bb[1] - 0.05, bb[4] + 0.05, bb[2] - 0.05, bb[5] + 0.05, "MK")
        ob = new_object(f"EL_ClashMarker_{n:04d}_{i}", p4.make_mesh(f"EL_ClashMarker_{n:04d}", g, M), C["MK"],
                        (0, 0, 0), {"BIM_Category": "Clash Marker"})
        ob.display_type = "WIRE"
    return len(ids)


def add_camera(C, site):
    lv = site.lv("L03")
    loc = Vector((2.6, 38.6, lv["F"] + 1.65))
    target = Vector((11.5, 31.5, lv["zt"] + 0.05))
    cd = bpy.data.cameras.new(CAM_NAME)
    cd.lens, cd.clip_start, cd.clip_end = 18.0, 0.05, 400.0
    ob = new_object(CAM_NAME, cd, C["CAM"], loc, {"BIM_Category": "Review Camera",
                                                  "BIM_Note": "Stage 06 visual check: L03 west wing cable trays"})
    ob.rotation_euler = (target - loc).to_track_quat("-Z", "Y").to_euler()
    return {"name": CAM_NAME, "location": [round(v, 3) for v in loc], "target": [round(v, 3) for v in target],
            "lens_mm": 18.0, "active_camera_changed": False}


# =============================================================================
# 5. QUANTITIES AND REPORT
# =============================================================================
def quantities(pl, clash, st, meta):
    els = pl.els
    length = defaultdict(float)
    fittings, supports, equipment = Counter(), Counter(), Counter()
    for el in els:
        t, c = el["typ"], el["cat"]
        if c in ("Cable Tray", "Busbar Trunking"):
            length[t] += el["length"]
        if t.startswith("Cable Tray Run"):
            fittings["Cable Tray Bend 90 (horizontal)"] += el["extra"]["corners"]
            fittings["Cable Tray Riser Bend 45 (hop over services)"] += el["extra"]["riser_bends_45"]
            fittings["Cable Tray End Plate"] += el["extra"]["end_plates"]
        elif c == "Cable Tray Fitting":
            fittings[t] += 1
        elif "Support" in c:
            supports[t] += 1
        elif "Equipment" in c:
            equipment[t] += 1
    lum = Counter(el["level"] for el in els if el["cat"] == "Lighting Fixture")
    planned, placed = sum(st["lum_planned"].values()), sum(st["lum_placed"].values())
    hops = sum(el["extra"]["hops"] for el in els if el["typ"].startswith("Cable Tray Run"))
    bwo = [{"id": el["id"], "type": el["typ"], "level": el["level"], "box": [round(c, 3) for c in el["bb"]],
            **el["extra"]} for el in els if el["cat"].startswith("Builder")]
    return OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "06 Electrical and Cable Trays"),
        ("disclaimer", DISCLAIMER), ("generated", meta["generated"]), ("input", meta["input"]),
        ("output", meta["output"]), ("objects_total", len(els)),
        ("linked_instances", {"objects": len(els), "unique_meshes": meta["unique_meshes"],
                              "vertices_total": sum(len(el["geo"].v) for el in els)}),
        ("colour", {"all electrical containment": "signal yellow sRGB(255, 196, 0); not used by Stages 01-05"}),
        ("count_by_category", dict(sorted(Counter(el["cat"] for el in els).items()))),
        ("count_by_system", dict(Counter(el["sys"] for el in els))),
        ("count_by_level", dict(sorted(Counter(el["level"] for el in els).items()))),
        ("length_m_by_type", {k: round(v, 2) for k, v in sorted(length.items())}),
        ("tray_hops_over_services", hops),
        ("fittings", dict(sorted(fittings.items()))),
        ("supports", dict(sorted(supports.items()))),
        ("supports_skipped_due_to_obstacles", st["supports_skipped"]),
        ("equipment", dict(sorted(equipment.items()))),
        ("luminaires_by_level", dict(sorted(lum.items()))),
        ("luminaires", {"grid_positions_planned": planned, "placed": placed, "omitted": planned - placed,
                        "omitted_reason": "obstacle at the ceiling position after shift up to 1.0 m (first hit "
                                          "object prefix counted)",
                        "omitted_first_hit_by_prefix": dict(st["lum_omitted_by"].most_common())}),
        ("routing_decisions", st["decisions"]),
        ("builders_work_proposed", bwo),
        ("clash_check", OrderedDict([
            ("scope", "Stage 06 geometry only: mesh intersection against physical objects of Stages 01-05 and "
                      "between Stage 06 systems; clearances not checked"),
            ("stats", clash["stats"]), ("router_tests", st["router_tests"]),
            ("hard_clashes_existing", len(clash["existing"])), ("hard_clashes_internal", len(clash["internal"])),
            ("penetrations_in_proposed_openings", len(clash["bwo"])),
            ("existing", clash["existing"]), ("internal", clash["internal"]), ("penetrations", clash["bwo"])])),
        ("review_camera", meta["camera"]),
        ("reserved_zones_used", {"RSV-EL-TRAY x4 (Stage 3)": "wing tray lanes along the band x 7.5-7.9 (+ mirror); "
                                                             "actual tray axis per level in routing_decisions",
                                 "Core ELEC riser (Stage 1)": "rising busbar, vertical ladder, floor boards",
                                 "Core ICT riser (Stage 1)": "vertical LV / data ladder"}),
        ("open_items_carried", {"stage_03_3": {"hydraulic_trapeze_support_pairs_intersecting": 24,
                                               "structural_openings_awaiting_approval": 28,
                                               "anchor_details_awaiting_confirmation": 96},
                                "stage_04": {"proposed_openings_awaiting_approval": 18},
                                "stage_05": {"proposed_L01_slab_openings_awaiting_approval": 2}}),
    ])


def report_text(Q):
    cc, lu = Q["clash_check"], Q["luminaires"]
    lanes = " / ".join(f"{v:g}" for v in sorted({d["value"] for d in Q["routing_decisions"]
                                                    if d["item"].endswith("lane x")}))
    L = ["HORIZON BUSINESS CENTER - STAGE 06 - ЕЛЕКТРИКА ТА КАБЕЛЬНІ ЛОТКИ - КОРОТКИЙ ЗВІТ", "=" * 78,
         "Концептуальна візуалізаційна модель (ШІ). Не для будівництва, не сертифікована. Без електротехнічних розрахунків.",
         f"Вхід: {Q['input']['file']} (md5 {Q['input']['md5']}); вихід: {Q['output']}. Рендеринг не виконувався.",
         "", "1. ЩО СТВОРЕНО (фактичні кількості)",
         f"   Об'єктів Stage 06: {Q['objects_total']}; унікальних mesh: {Q['linked_instances']['unique_meshes']} "
         "(світильники та кріплення ділять геометрію).",
         "   Колір усіх електричних трас: сигнальний жовтий (у Stage 01-05 не використовувався).",
         "   Довжини, м: " + ", ".join(f"{k} {v}" for k, v in Q["length_m_by_type"].items()) + ".",
         f"   Підйомів лотків над іншими мережами: {Q['tray_hops_over_services']}.",
         "   Фітинги: " + ", ".join(f"{k} {v}" for k, v in Q["fittings"].items()) + ".",
         "   Кріплення: " + ", ".join(f"{k} {v}" for k, v in Q["supports"].items())
         + f"; не встановлено через перешкоди: {Q['supports_skipped_due_to_obstacles']}.",
         "   Щити та обладнання: " + ", ".join(f"{k} {v}" for k, v in Q["equipment"].items()) + ".",
         f"   Світильники: {lu['placed']} з {lu['grid_positions_planned']} позицій; пропущено {lu['omitted']}.",
         "   По поверхах: " + ", ".join(f"{k} {v}" for k, v in Q["luminaires_by_level"].items()) + ".",
         f"   Оглядова камера: {Q['review_camera']['name']} (L03, західне крило); активна камера сцени не змінена.",
         "", "2. ПЕРЕВІРКА НОВОЇ ГЕОМЕТРІЇ (останній прогін генерації)",
         "   Приховані об'єкти (фасад) - положення з координат об'єкта (метод Stage 05).",
         f"   Жорсткі колізії з Stage 01-05: {cc['hard_clashes_existing']}; між системами Stage 06: "
         f"{cc['hard_clashes_internal']}.",
         f"   Проходи через запропоновані отвори: {cc['penetrations_in_proposed_openings']}. Зазори не перевірялись.",
         "", "3. ВІДКРИТІ ПИТАННЯ",
         f"   - {len(Q['builders_work_proposed'])} запропонованих отворів у стінах ядра (лотки, шинопровід) чекають "
         "погодження.",
         "   - Немає розрахунку навантажень, кабелів і падіння напруги; розміри лотків і щитів умовні.",
         "   - Окремі кабелі, розетки, вимикачі та внутрішня будова щитів не моделювались (за завданням).",
         "   - Один поверховий щит на поверх у шахті ELEC; щити крил не моделювались.",
         "   - ГРЩ у східній ланці L01 - пропозиція; потрібне погодження архітектора. Ввід мережі - 'by others'.",
         "   - Стелі не змодельовані; світильники на умовній позначці стелі.",
         f"   - Лотки крил: вісь x {lanes} - в осі резерву RSV-EL-TRAY (x 7.70 / 51.10) траса перетиналась з "
         "об'єктами попередніх стадій, тому зміщена; лоток частково поза резервною смугою.",
         f"   - Пропущено світильників: {lu['omitted']}, підвісів: {Q['supports_skipped_due_to_obstacles']} (перешкоди); "
         "див. JSON.",
         "   Перенесено без змін: Stage 03.3 - 24 пари опор, 28 отворів, 96 анкерних вузлів; Stage 04 - 18 отворів; "
         "Stage 05 - 2 отвори.",
         "   Модель не готова до будівництва."]
    if cc["hard_clashes_existing"] or cc["hard_clashes_internal"]:
        L.insert(-2, "   - НЕВИРІШЕНІ КОЛІЗІЇ: див. JSON clash_check; маркери в EL_94_CLASH_MARKERS.")
    return "\n".join(L) + "\n"


# =============================================================================
# 6. ROLLBACK, MAIN
# =============================================================================
def rollback():
    obs = {ob.name: ob for ob in bpy.data.objects if ob.get("HBC_Stage") == STAGE}
    root = bpy.data.collections.get(ROOT)
    if root:
        obs.update({ob.name: ob for ob in root.all_objects})
    data = [ob.data for ob in obs.values() if ob.data is not None]
    if obs:
        bpy.data.batch_remove(list(obs.values()))
    if root:
        for c in [*root.children_recursive, root]:
            bpy.data.collections.remove(c)
    for name in (TXT_Q, TXT_E, TXT_R):
        if bpy.data.texts.get(name):
            bpy.data.texts.remove(bpy.data.texts[name])
    orphans = [d for d in data if d.users == 0]
    orphans += [m for m in bpy.data.meshes if m.users == 0 and m.name.startswith("EL_") and m not in orphans]
    orphans += [m for m in bpy.data.materials if m.users == 0 and m.name.startswith("EL_")]
    if orphans:
        bpy.data.batch_remove(orphans)
    return bool(obs or root)


def main():
    a = p4.parse_args(sys.argv)
    t0 = time.time()
    install_hooks()
    src = bpy.data.filepath
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or HERE, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    if not bpy.data.collections.get("FIRE_PROTECTION_SYSTEMS"):
        raise RuntimeError("Stage 05 collection FIRE_PROTECTION_SYSTEMS not found - run on HORIZON_BC_STAGE_05.blend.")
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    meta = {"generated": time.strftime("%Y-%m-%d %H:%M:%S"),
            "input": {"file": os.path.basename(src), "md5": p4.file_md5(src) if src and os.path.isfile(src) else None},
            "output": os.path.basename(out)}
    if rollback():
        print("Stage 06: previous Stage 06 objects removed")
    site = Site()
    obs = Obstacles()
    pl = p4.Plan(site)
    st = {"runs": [], "supports": 0, "supports_skipped": 0, "decisions": [], "route_hits": Counter(),
          "lum_planned": Counter(), "lum_placed": Counter(), "lum_omitted_by": Counter()}
    build_main_lv(pl)
    build_risers(pl, site)
    for lv in site.occ:
        build_floor_trays(pl, obs, site, lv["code"], st)
    build_lights(pl, obs, site, st)
    st["router_tests"] = obs.tests
    print(f"Stage 06: {len(pl.els)} elements, luminaires {sum(st['lum_placed'].values())}/"
          f"{sum(st['lum_planned'].values())}, supports {st['supports']} (+{st['supports_skipped']} skipped), "
          f"router tests {obs.tests} ({time.time() - t0:.1f} s)")
    for d in st["decisions"]:
        if not d["clash_free"]:
            print("  ROUTE-NOT-FREE", d["level"], d["item"], d["value"], d["first_hit"])
    M = build_materials()
    C = build_collections(site)
    meta["unique_meshes"] = materialize(pl, C, M)
    lc = p4.find_lc(bpy.context.view_layer.layer_collection, COLL_TAIL["BWO"])
    if lc:
        lc.exclude = True
    meta["camera"] = add_camera(C, site)
    clash = p4.clash_check(pl)
    n_mk = add_markers(pl, clash, C, M)
    print(f"Stage 06 clash check: existing {len(clash['existing'])}, internal {len(clash['internal'])}, "
          f"in proposed openings {len(clash['bwo'])}, markers {n_mk} ({clash['stats']['seconds']} s)")
    for r in clash["existing"][:40]:
        print("  CLASH", r["element"], r["type"], "x", r["obstacle"])
    for r in clash["internal"][:40]:
        print("  INTERNAL", r["a"], r["a_type"], "x", r["b"], r["b_type"])
    Q = quantities(pl, clash, st, meta)
    E = {"project": "HORIZON BUSINESS CENTER", "stage": "06", "disclaimer": DISCLAIMER,
         "elements": [{"id": el["id"], "name": el["name"], "category": el["cat"], "type": el["typ"],
                       "system": el["sys"], "level": el["level"], "zone": el["side"], "size": el["size"],
                       "length_m": el["length"], "collection": el["collection"],
                       "bbox": [round(c, 3) for c in el["bb"]]} for el in pl.els]}
    rep = report_text(Q)
    qs, es = json.dumps(Q, indent=1, ensure_ascii=False), json.dumps(E, separators=(",", ":"), ensure_ascii=False)
    os.makedirs(rep_dir, exist_ok=True)
    for name, body in ((TXT_Q, qs), (TXT_E, es), (TXT_R, rep)):
        p4.write_text_block(name, body)
        with open(os.path.join(rep_dir, name), "w", encoding="utf-8", newline="\n") as fh:
            fh.write(body)
    sc = bpy.context.scene
    sc["HBC_Stage6_prev_stage"] = sc.get("HBC_Stage", 5)
    sc["HBC_Stage"] = STAGE
    if a["save"] and bpy.app.background:
        bpy.ops.wm.save_as_mainfile(filepath=out, compress=True)
        print(f"Stage 06: saved {out}")
    print(f"Stage 06: reports in {rep_dir}; total {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()
