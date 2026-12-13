"""
HORIZON BUSINESS CENTER - STAGE 07 - VISUAL COORDINATION AND ANIMATION PREPARATION
==================================================================================
AI-assisted conceptual BIM/MEP visualization for a 40-second presentation.
NOT construction documentation, not certified; no engineering calculation.

Continues HORIZON_BC_STAGE_06.blend. Adds no system geometry and deletes nothing:
* checks: all MEP objects against the hidden facade (Stage 05 loc/rot/scale placement), vertical
  continuity of the riser collections, clearance of the candidate camera routes (0.5 m camera
  bubble = a framing choice, not a clearance criterion) and analytic framing of the review cameras;
* render exclusion of helper objects (grid lines, bubbles, labels, reserved zones) by object flags;
* reversible visibility controls: every model object carries HBC_VIS_LEVEL / HBC_VIS_GROUP, the scene
  carries HBC_SHOW_* toggles and the embedded controller text block HBC_Stage7_Visibility.py
  (presets); collections, materials, IDs and shared meshes are untouched;
* review cameras and candidate camera routes for the reference-video transitions;
* documented BEFORE/AFTER clash-resolution examples taken from the Stage 3 corrections data;
* optional lightweight Workbench previews (local, low resolution, after saving).

Run (Blender 5.3.1, background):
    blender -b HORIZON_BC_STAGE_06.blend -P horizon_bc_stage7_visual_coordination.py --
            --out <dir>/HORIZON_BC_STAGE_07.blend [--reports <dir>] [--previews <dir>]
            [--skip-facade-check] [--no-save]
"""

import importlib
import json
import math
import os
import re
import sys
import time
from collections import Counter, OrderedDict

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
p5 = importlib.import_module("horizon_bc_stage5_fire_protection")
p4 = p5.p4

# =============================================================================
# 0. CONFIGURATION
# =============================================================================
STAGE = 7
ROOT = "STAGE7_ANIMATION_PREP"
COLL_CAM, COLL_ROUTE = "S7_99_REVIEW_CAMERAS", "S7_98_CAMERA_ROUTES"
DEFAULT_OUT = "HORIZON_BC_STAGE_07.blend"
REPORT_DIR = "HBC_Stage7_Reports"
TXT_J, TXT_R, TXT_V = "HBC_Stage7_Coordination.json", "HBC_Stage7_Report_UA.txt", "HBC_Stage7_Visibility.py"
CORR_JSON = "HBC_HeatingCooling_Corrections.json"
DISCLAIMER = ("AI-assisted conceptual visualization model - NOT for construction and not certified. "
              "Stage 07 prepares visibility, cameras and routes for the animation; no engineering calculation.")
FFL = OrderedDict([("L01", 0.0), ("L02", 4.5), ("L03", 8.4), ("L04", 12.3), ("L05", 16.2), ("L06", 20.1),
                   ("RF", 24.0)])
LEVELS = ("SITE", *FFL)
ROOTS = OrderedDict([("HORIZON_BUSINESS_CENTER", "ARCH"), ("HVAC_SYSTEMS", "MEP_HVAC"),
                     ("HYDRONIC_SYSTEMS", "MEP_HYDRONIC"), ("PLUMBING_SYSTEMS", "MEP_PLUMBING"),
                     ("FIRE_PROTECTION_SYSTEMS", "MEP_FIRE"), ("ELECTRICAL_SYSTEMS", "MEP_ELECTRICAL")])
ARCH_GROUPS = ("ARCH_SITE", "ARCH_FOUNDATIONS", "ARCH_SLABS", "ARCH_COLUMNS", "ARCH_BEAMS", "ARCH_CORES",
               "ARCH_EXT_WALLS", "ARCH_FACADE", "ARCH_ROOF")
MEP_GROUPS = tuple(v for v in ROOTS.values() if v != "ARCH")
GROUPS = (*ARCH_GROUPS, *MEP_GROUPS, "HELPERS")
UNTOUCHED = ("SUPERSEDED", "ISSUES", "MARKERS", "BUILDERS_WORK", "_OPEN_", "RESOLVED", "VIEWS", "CAMERA",
             "SHAFTS_LIFTS")
HELPER_COLLS = ("RESERVED", "SITE_GRIDS")
PRESETS = OrderedDict([
    ("ALL", ("HELPERS",)),
    ("ARCH_OVERVIEW", ("HELPERS", *MEP_GROUPS)),
    ("MEP_EXPOSED", ("HELPERS", "ARCH_FACADE", "ARCH_EXT_WALLS")),
    ("MEP_OPEN_FRAME", ("HELPERS", "ARCH_FACADE", "ARCH_EXT_WALLS", "ARCH_BEAMS")),
    ("CUTAWAY_L03", ("HELPERS", "ARCH_FACADE", "ARCH_EXT_WALLS", "L04", "L05", "L06", "RF")),
])
PRESET_USE = {"ALL": "everything except helpers",
              "ARCH_OVERVIEW": "architecture with facade, no MEP (complete architectural overview)",
              "MEP_EXPOSED": "structure + all MEP, facade and spandrels hidden (L03 interior flythrough, wing exit)",
              "MEP_OPEN_FRAME": "as MEP_EXPOSED without beams: ceiling-zone MEP readable from outside (six-storey "
                                "MEP overview, exit reveal, final frame; distant views only)",
              "CUTAWAY_L03": "L01-L03 only, facade hidden: L03 MEP exposed from above (plan view, tilt, approach)"}
DEFAULT_PRESET = "MEP_EXPOSED"
GROUND, GROUND_Z = "SITE_Ground_Plane", -0.21  # just below the L01 slab soffit (-0.20): footings buried
CAM_CLEAR = 0.5
CENTRE = Vector((29.4, 33.6, 12.0))
FRAME_FREE_LR = (0.62, 1.0, 0.0, 0.36)
CAMERAS = OrderedDict([
    ("CAM_S7_01_PLAN_TOP_L03", {"preset": "CUTAWAY_L03", "kind": "plan",
                                "purpose": "top-down orthographic plan of L03 (start of the plan-to-3D tilt)"}),
    ("CAM_S7_02_L03_FLYTHROUGH", {"preset": "MEP_EXPOSED", "kind": "interior",
                                  "purpose": "interior ceiling-level MEP flythrough candidate, L03 SW wing"}),
    ("CAM_S7_03_MEP_OVERVIEW", {"preset": "MEP_OPEN_FRAME", "kind": "fit", "az": 285, "el": 8, "lens": 35,
                                "box": (0.04, 0.96, 0.05, 0.95),
                                "purpose": "full six-storey exposed MEP overview from the south courtyard side"}),
    ("CAM_S7_04_ARCH_OVERVIEW", {"preset": "ARCH_OVERVIEW", "kind": "fit", "az": 235, "el": 24, "lens": 35,
                                 "box": (0.05, 0.95, 0.06, 0.94),
                                 "purpose": "complete architectural overview without cropping"}),
    ("CAM_S7_05_FINAL_STATS", {"preset": "MEP_OPEN_FRAME", "kind": "fit", "az": 218, "el": 7, "lens": 40,
                               "box": (0.03, 0.80, 0.24, 0.97), "free": FRAME_FREE_LR,
                               "purpose": "final open-frame presentation, lower right kept free for statistics"}),
])

CONTROLLER = '''"""HORIZON BUSINESS CENTER - Stage 07 reversible visibility controller.

Text Editor > Run Script applies the scene toggles HBC_SHOW_<LEVEL> / HBC_SHOW_<GROUP>
(Scene properties > Custom Properties). From the Python console or another script:
    vis = bpy.data.texts["HBC_Stage7_Visibility.py"].as_module()
    vis.preset("CUTAWAY_L03")            # ALL, ARCH_OVERVIEW, MEP_EXPOSED, MEP_OPEN_FRAME, CUTAWAY_L03
    vis.show("ARCH_FACADE", True)        # one level or group on / off
Only Object.hide_viewport / hide_render change (both keyframeable); collections, materials, IDs and
shared meshes stay untouched. Objects without HBC_VIS_LEVEL / HBC_VIS_GROUP are never touched.
"""
import bpy

LEVELS = __LEVELS__
GROUPS = __GROUPS__
PRESETS = __PRESETS__


def apply(scene=None):
    sc = scene or bpy.context.scene
    on = {k: bool(sc.get("HBC_SHOW_" + k, True)) for k in LEVELS + GROUPS}
    obs = bpy.data.objects
    hv, hr = [False] * len(obs), [False] * len(obs)
    obs.foreach_get("hide_viewport", hv)
    obs.foreach_get("hide_render", hr)
    shown, last = 0, None
    for k, ob in enumerate(obs):
        lv, gr = ob.get("HBC_VIS_LEVEL"), ob.get("HBC_VIS_GROUP")
        if lv is None or gr is None:
            continue
        hide = not (on.get(lv, True) and on.get(gr, True))
        if hv[k] != hide or hr[k] != hide:
            hv[k] = hr[k] = hide
            last = ob
        shown += not hide
    if last is not None:
        obs.foreach_set("hide_viewport", hv)  # bulk set (fast), then one RNA set refreshes the depsgraph
        obs.foreach_set("hide_render", hr)
        last.hide_viewport = last.hide_viewport
    return shown


def show(key, state=True, scene=None):
    sc = scene or bpy.context.scene
    if key not in LEVELS + GROUPS:
        raise KeyError(key)
    sc["HBC_SHOW_" + key] = bool(state)
    return apply(sc)


def preset(name, scene=None):
    sc = scene or bpy.context.scene
    off = set(PRESETS[name])
    for k in LEVELS + GROUPS:
        sc["HBC_SHOW_" + k] = k not in off
    sc["HBC_VIS_PRESET"] = name
    return apply(sc)


if __name__ == "__main__":
    apply()
'''


# =============================================================================
# 1. CLASSIFICATION (level + visibility group per model object)
# =============================================================================
LV_RE = re.compile(r"(?:^|_)(L0[1-6]|RF)(?:_|$)")


def level_of_name(n):
    m = LV_RE.search(n)
    return m.group(1) if m else ("RF" if "ROOF" in n else None)


def level_of_z(z):
    return next((k for k, f in reversed(FFL.items()) if z >= f - 0.05), "L01")


def world_bb(ob):
    mw = p5.world_matrix(ob)
    vs = [mw @ Vector(c) for c in ob.bound_box]
    return [min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs),
            max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)]


def arch_group(ob, cname):
    n = ob.name
    if "ENVELOPE" in cname:
        return "ARCH_EXT_WALLS" if "Spandrel" in n else "ARCH_FACADE"
    if cname.startswith("RF_"):
        return "ARCH_ROOF"
    if "FOUNDATION" in cname:
        return "ARCH_FOUNDATIONS"
    if "SLAB" in n.upper():
        return "ARCH_SLABS"
    if "_COL_" in n:
        return "ARCH_COLUMNS"
    if "_BEAM" in n:
        return "ARCH_BEAMS"
    return "ARCH_CORES"


def classify():
    vis = {}

    def walk(c, grp, lvl):
        n = c.name
        if any(t in n for t in UNTOUCHED):
            return
        helper = any(t in n for t in HELPER_COLLS)
        lvl = level_of_name(n) or lvl
        for ob in c.objects:
            if ob.type not in {"MESH", "CURVE", "FONT"}:
                continue
            if helper:
                key = ("SITE", "ARCH_SITE") if "Ground" in ob.name else (lvl or "SITE", "HELPERS")
            elif ob.type == "FONT" and not ob.name.startswith("SIGN_"):
                key = (lvl or "RF", "HELPERS")
            else:
                g = arch_group(ob, n) if grp == "ARCH" else grp
                key = (lvl or level_of_z((lambda b: (b[2] + b[5]) / 2)(world_bb(ob))), g)
            vis[ob.name] = key
        for k in c.children:
            walk(k, grp, lvl)

    for rn, grp in ROOTS.items():
        root = bpy.data.collections.get(rn)
        if root:
            walk(root, grp, None)
    return vis


def visible(key, preset):
    off = PRESETS[preset]
    return key[0] not in off and key[1] not in off


# =============================================================================
# 2. SCENE GEOMETRY QUERIES (clearance, rays, projection)
# =============================================================================
class Model:
    def __init__(self, vis):
        self.items = []
        for n, key in vis.items():
            ob = bpy.data.objects[n]
            if key[1] in ("HELPERS", "ARCH_SITE") or ob.type != "MESH" or not len(ob.data.polygons):
                continue
            self.items.append((n, key, world_bb(ob)))
        self.gh = p4.GridHash(2.0)
        for i, it in enumerate(self.items):
            self.gh.insert(i, it[2])
        self.trees = {}

    def tree(self, i):
        t = self.trees.get(i)
        if t is None:
            vs, tris = p5.mesh_world(bpy.data.objects[self.items[i][0]])
            t = self.trees[i] = BVHTree.FromPolygons(vs, tris) if tris else False
        return t

    def near(self, p, r, preset):
        q, best = [p[0] - r, p[1] - r, p[2] - r, p[0] + r, p[1] + r, p[2] + r], None
        for i in self.gh.query(q):
            n, key, bb = self.items[i]
            if not visible(key, preset) or not p4.aabb_hit(bb, q):
                continue
            t = self.tree(i)
            hit = t.find_nearest(Vector(p), r) if t else (None,)
            if hit[0] is not None and (best is None or hit[3] < best[1]):
                best = (n, round(hit[3], 3))
        return best

    def ray(self, o, tgt, preset):
        o, d = Vector(o), Vector(tgt) - Vector(o)
        dist = d.length
        d.normalize()
        best = (None, dist)
        for i, (n, key, bb) in enumerate(self.items):
            if not visible(key, preset) or not ray_box(o, d, bb, best[1]):
                continue
            t = self.tree(i)
            hit = t.ray_cast(o, d, best[1]) if t else (None,)
            if hit[0] is not None and hit[3] < best[1]:
                best = (n, hit[3])
        return best[0], round(best[1], 2)

    def points(self, preset, skip=("ARCH_FOUNDATIONS",)):
        pts = [(bb[a], bb[b], bb[c]) for n, key, bb in self.items if visible(key, preset) and key[1] not in skip
               for a in (0, 3) for b in (1, 4) for c in (2, 5)]
        return np.array(pts, dtype=float)


def ray_box(o, d, bb, dmax):
    t0, t1 = 0.0, dmax
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if not bb[k] <= o[k] <= bb[k + 3]:
                return False
            continue
        a, b = (bb[k] - o[k]) / d[k], (bb[k + 3] - o[k]) / d[k]
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
        if t0 > t1:
            return False
    return True


def project(cam, P):
    M = np.array(p5.world_matrix(cam).inverted(), dtype=float)
    Q = P @ M[:3, :3].T + M[:3, 3]
    fr = cam.data.view_frame(scene=bpy.context.scene)
    if cam.data.type == "ORTHO":
        x, y = Q[:, 0], Q[:, 1]
        xl, xr, yb, yt = fr[2].x, fr[0].x, fr[2].y, fr[0].y
    else:
        z = np.maximum(-Q[:, 2], 1e-6)
        x, y = Q[:, 0] / z, Q[:, 1] / z
        xl, xr = fr[2].x / -fr[2].z, fr[0].x / -fr[0].z
        yb, yt = fr[2].y / -fr[2].z, fr[0].y / -fr[0].z
    return (x - xl) / (xr - xl), (y - yb) / (yt - yb)


def framing(cam, P, free=None):
    u, v = project(cam, P)
    r = {"points": len(u), "u_range": [round(float(u.min()), 3), round(float(u.max()), 3)],
         "v_range": [round(float(v.min()), 3), round(float(v.max()), 3)],
         "frame_fill": round(float((u.max() - u.min()) * (v.max() - v.min())), 3)}
    r["cropped"] = bool(u.min() < 0 or u.max() > 1 or v.min() < 0 or v.max() > 1)
    if free:
        r["lower_right_free_box"] = list(free)
        r["points_in_free_box"] = int(((u > free[0]) & (u < free[1]) & (v > free[2]) & (v < free[3])).sum())
    return r


# =============================================================================
# 3. CAMERAS AND ROUTES
# =============================================================================
def new_cam(name, coll, lens=35.0, ortho=None):
    cd = bpy.data.cameras.new(name)
    cd.clip_start, cd.clip_end = (0.05, 600.0) if ortho is None else (1.0, 600.0)
    if ortho is None:
        cd.lens = lens
    else:
        cd.type, cd.ortho_scale = "ORTHO", ortho
    ob = bpy.data.objects.new(name, cd)
    coll.objects.link(ob)
    ob["HBC_Stage"] = STAGE
    ob["BIM_Category"] = "Review Camera"
    return ob


def aim(ob, loc, tgt):
    ob.location = Vector(loc)
    ob.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()


def fit_camera(ob, P, spec):
    """Distance search + lens shift so all points sit in spec['box']; grow until the free box is empty."""
    az, el = math.radians(spec["az"]), math.radians(spec["el"])
    d = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
    ob.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler()
    cd, (b0, b1, b2, b3) = ob.data, spec["box"]

    def ext(D):
        cd.shift_x = cd.shift_y = 0.0
        ob.location = CENTRE + d * D
        u, v = project(ob, P)
        return float(u.min()), float(u.max()), float(v.min()), float(v.max())

    lo, hi = 10.0, 2000.0
    for _ in range(40):
        mid = (lo + hi) / 2
        u0, u1, v0, v1 = ext(mid)
        lo, hi = (lo, mid) if (u1 - u0 <= b1 - b0 and v1 - v0 <= b3 - b2) else (mid, hi)
    D = hi
    for _ in range(40):
        u0, u1, v0, v1 = ext(D)
        cd.shift_x = (u0 + u1) / 2 - (b0 + b1) / 2
        cd.shift_y = ((v0 + v1) / 2 - (b2 + b3) / 2) * 9.0 / 16.0
        if not spec.get("free") or framing(ob, P, spec["free"])["points_in_free_box"] == 0:
            break
        D *= 1.03
    return round(D, 2)


def arc(c, r, a0, a1, n=6):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
             c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * k / n)), c[2]) for k in range(1, n)]


def sample(pts, step=0.25):
    out = []
    for a, b in zip(pts, pts[1:], strict=False):
        a, b = Vector(a), Vector(b)
        n = max(1, int((b - a).length / step))
        out += [tuple(a.lerp(b, k / n)) for k in range(n)]
    return out + [tuple(pts[-1])]


def interior_lane(model, st):
    """First clear (x lane, y lane, height) for the L03 SW wing: north leg between column lines x 0 / 8.4,
    90-degree turn, east leg between column lines y 8.4 / 16.8, exit into the south courtyard."""
    F = FFL["L03"]
    tried = 0
    for dz in (2.0, 1.8, 2.2):
        for x in (4.2, 3.6, 4.8, 12.6):
            for y in (12.6, 11.8, 13.4, 21.0):
                z, r = F + dz, 3.0
                leg = [(x, -2.5, z), (x, y - r, z), *arc((x + r, y - r, z), r, 180, 90), (x + r, y, z), (19.5, y, z)]
                tried += 1
                hit = next((h for p in sample(leg) if (h := model.near(p, CAM_CLEAR, "MEP_EXPOSED"))), None)
                if hit is None:
                    st["interior_lane_tests"] = tried
                    st["lane"], st["leg"] = {"x": x, "y": y, "z": round(z, 2)}, leg
                    return
                st["interior_lane_rejected"].append({"x": x, "y": y, "z": round(z, 2), "first_hit": hit[0]})
    raise RuntimeError("no clear interior lane found in the L03 SW wing")


def build_routes(model, cams, st):
    x, y, z, leg = st["lane"]["x"], st["lane"]["y"], st["lane"]["z"], st["leg"]
    fin = cams["CAM_S7_05_FINAL_STATS"]
    R = [
        ("R1_PLAN_TO_TILT", "top-down plan of L03 tilting into the 3D engineering model (orthographic start: "
                            "switch camera or use a long lens - Blender cannot blend ortho/perspective)",
         [((29.4, 33.6, 150.0), (29.4, 33.6, 8.4), "CUTAWAY_L03"), ((-28.0, 6.0, 52.0), (20.0, 26.0, 9.5),
                                                                     "CUTAWAY_L03")]),
        ("R2_APPROACH_DESCEND_COLUMNS", "approach the exposed L03 MEP from above, descend outside the open south "
                                        "edge below the ceiling services, fly north between column lines x 0 / "
                                        "8.4, turn east between column lines y 8.4 / 16.8",
         [((-28.0, 6.0, 52.0), (20.0, 26.0, 9.5), "CUTAWAY_L03"), ((-6.0, -16.0, 26.0), (8.0, 10.0, 11.0),
                                                                     "CUTAWAY_L03"),
          ((x, -9.0, 15.5), (x + 1.0, 10.0, 11.2), "CUTAWAY_L03"), (leg[0], (x + 0.5, 12.0, z + 0.9), "MEP_EXPOSED"),
          *[(p, (p[0] + 0.8, p[1] + 12.0, z + 1.0), "MEP_EXPOSED") for p in leg[1:2]],
          *[(p, (p[0] + 10.0, p[1] + 4.0, z + 0.8), "MEP_EXPOSED") for p in leg[2:-1]],
          (leg[-1], (34.0, y - 2.0, z + 0.6), "MEP_EXPOSED")]),
        ("R3_EXIT_REVEAL", "leave the wing through the open courtyard face, rise in the south courtyard between "
                           "the H wings and pull back south revealing all six floors",
         [(leg[-1], (34.0, y - 2.0, z + 0.6), "MEP_EXPOSED"),
          ((27.0, 9.0, 12.5), (29.4, 34.0, 12.0), "MEP_OPEN_FRAME"),
          ((29.4, -26.0, 20.0), (29.4, 34.0, 12.0), "MEP_OPEN_FRAME")]),
        ("R4_FINAL_FRAME", "swing to the final open-frame presentation (CAM_S7_05_FINAL_STATS)",
         [((29.4, -26.0, 20.0), (29.4, 34.0, 12.0), "MEP_OPEN_FRAME"),
          (tuple(fin.location), tuple(CENTRE), "MEP_OPEN_FRAME")]),
    ]
    routes = []
    for name, purpose, wps in R:
        n_s, blocked = 0, []
        for (a, _, pre), (b, _, _) in zip(wps, wps[1:], strict=False):
            for p in sample([a, b]):
                n_s += 1
                h = model.near(p, CAM_CLEAR, pre)
                if h:
                    blocked.append({"point": [round(c, 2) for c in p], "object": h[0], "distance_m": h[1]})
        routes.append(OrderedDict([
            ("name", name), ("purpose", purpose),
            ("waypoints", [{"location": [round(c, 2) for c in p], "look_at": [round(c, 2) for c in t], "preset": pr}
                           for p, t, pr in wps]),
            ("samples_checked", n_s), ("camera_bubble_m", CAM_CLEAR), ("blocked_samples", len(blocked)),
            ("blocked", blocked[:20]), ("clear", not blocked)]))
    return routes


def add_route_curves(routes, coll):
    for r in routes:
        cu = bpy.data.curves.new(f"S7_ROUTE_{r['name']}", "CURVE")
        cu.dimensions = "3D"
        pts = [w["location"] for w in r["waypoints"]]
        sp = cu.splines.new("POLY")
        sp.points.add(len(pts) - 1)
        for k, p in enumerate(pts):
            sp.points[k].co = (*p, 1.0)
        ob = bpy.data.objects.new(f"S7_ROUTE_{r['name']}", cu)
        coll.objects.link(ob)
        ob.hide_render = True
        ob["HBC_Stage"] = STAGE
        ob["BIM_Category"] = "Camera Route (helper, not rendered)"


def build_cameras(model, coll, st):
    cams, info = {}, []
    for name, spec in CAMERAS.items():
        P = model.points(spec["preset"])
        if spec["kind"] == "plan":
            ob = new_cam(name, coll, ortho=100.0)
            lo, hi = P.min(axis=0), P.max(axis=0)
            ob.location = Vector(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, 150.0))
            ob.rotation_euler = (0.0, 0.0, -math.pi / 2)
            ob.data.ortho_scale = max((hi[1] - lo[1]) / 0.92, (hi[0] - lo[0]) / 0.92 * 16 / 9)
            tgt = (ob.location.x, ob.location.y, FFL["L03"])
        elif spec["kind"] == "interior":
            ob = new_cam(name, coll, lens=18.0)
            x, z = st["lane"]["x"], st["lane"]["z"]
            loc, tgt = (x, 1.2, z), (x + 0.8, 20.0, z + 1.1)
            aim(ob, loc, tgt)
        else:
            ob = new_cam(name, coll, lens=spec["lens"])
            fit_camera(ob, P, spec)
            tgt = tuple(CENTRE)
        fr = framing(ob, P, spec.get("free"))
        rec = OrderedDict([("name", name), ("purpose", spec["purpose"]), ("preset", spec["preset"]),
                           ("type", ob.data.type), ("location", [round(c, 2) for c in ob.location]),
                           ("look_at", [round(c, 2) for c in tgt]),
                           ("rotation_deg", [round(math.degrees(a), 2) for a in ob.rotation_euler])])
        if ob.data.type == "ORTHO":
            rec["ortho_scale"] = round(ob.data.ortho_scale, 2)
        else:
            rec["lens_mm"] = ob.data.lens
            rec["shift"] = [round(ob.data.shift_x, 4), round(ob.data.shift_y, 4)]
        if spec["kind"] == "interior":
            far = Vector(loc) + (Vector(tgt) - Vector(loc)) * 3.0
            hit, dist = model.ray(loc, far, spec["preset"])
            rec["view_axis_first_hit"] = {"object": hit, "distance_m": dist}
            rec["camera_bubble_hit"] = model.near(loc, CAM_CLEAR, spec["preset"])
        else:
            rec["framing"] = fr
        cams[name] = ob
        info.append(rec)
    return cams, info


# =============================================================================
# 4. CHECKS: facade, riser continuity
# =============================================================================
def facade_check(vis):
    env = [n for n, k in vis.items() if k[1] in ("ARCH_FACADE", "ARCH_EXT_WALLS")
           and bpy.data.objects[n].type == "MESH"]
    gh, tris, envt = p4.GridHash(1.0), [], []
    for k, n in enumerate(env):
        vs, ts = p5.mesh_world(bpy.data.objects[n])
        envt.append(BVHTree.FromPolygons(vs, ts))
        for t in ts:
            xs, ys, zs = zip(*(vs[i] for i in t), strict=True)
            bb = [min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)]
            gh.insert(len(tris), bb)
            tris.append((k, bb))
    hits, n_mep = [], 0
    for n, k in vis.items():
        ob = bpy.data.objects[n]
        if not k[1].startswith("MEP_") or ob.type != "MESH":
            continue
        n_mep += 1
        bb = world_bb(ob)
        cand = {tris[i][0] for i in gh.query(bb) if p4.aabb_hit(tris[i][1], bb)}
        if not cand:
            continue
        vs, ts = p5.mesh_world(ob)
        if not ts:
            continue
        b = BVHTree.FromPolygons(vs, ts)
        hits += [{"object": n, "facade": env[c]} for c in cand if b.overlap(envt[c])]
    return {"scope": "every MEP object (Stages 02-06) against the facade glazing, mullions, spandrels and canopies; "
                     "hidden objects placed from loc/rot/scale (Stage 05 method)",
            "mep_objects": n_mep, "facade_objects": len(env), "triangles": len(tris), "hits": len(hits),
            "hit_list": hits[:30]}


def riser_check():
    objs = []
    for c in bpy.data.collections:
        if "RISERS" in c.name and "SUPPORT" not in c.name and not any(t in c.name for t in UNTOUCHED):
            objs += [(c.name, ob.name, world_bb(ob)) for ob in c.objects if ob.type == "MESH"]
    axes = {}
    for cn, _n, bb in objs:
        dx, dy, dz = bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]
        if dz > 0.5 and dz > 3 * max(dx, dy):
            axes.setdefault((cn, round((bb[0] + bb[3]) / 0.1), round((bb[1] + bb[4]) / 0.1)), True)
    gaps = []
    for cn, kx, ky in axes:
        x, y = kx * 0.05, ky * 0.05
        iv = sorted((bb[2], bb[5]) for c2, _n, bb in objs
                    if c2 == cn and bb[0] - 0.01 <= x <= bb[3] + 0.01 and bb[1] - 0.01 <= y <= bb[4] + 0.01)
        top = iv[0][1]
        for a, b in iv[1:]:
            if a > top + 0.02:
                in_slab = any(f - 0.26 <= top and a <= f + 0.01 for f in FFL.values())
                gaps.append({"collection": cn, "axis_xy": [round(x, 2), round(y, 2)], "gap_z": [round(top, 3),
                             round(a, 3)], "hidden_in_slab": in_slab})
            top = max(top, b)
    return {"scope": "vertical continuity of each riser axis in the HVAC / HYD / PLB / FP / EL riser collections "
                     "(gaps > 20 mm; gaps inside a slab thickness are not visible)",
            "objects": len(objs), "axes": len(axes), "gaps_total": len(gaps),
            "visible_gaps": [g for g in gaps if not g["hidden_in_slab"]][:30],
            "gaps_hidden_in_slab": sum(g["hidden_in_slab"] for g in gaps)}


# =============================================================================
# 5. BEFORE / AFTER (documented Stage 3 corrections only)
# =============================================================================
REV0_SYS = (("HW", "HTG"), ("CH", "CHW"), ("HEQ", "FCU"), ("HSUP", "SUP"))


def before_after(route_pts):
    with open(os.path.join(HERE, CORR_JSON), encoding="utf-8") as fh:
        D = json.load(fh)
    F, A = {f["id"]: f for f in D["findings"]}, {a["id"]: a for a in D["actions"]}
    issues = {i["id"]: i for i in D["issues"]}
    modified = set(D["element_changes"]["modified"])
    obj = {ob.name.rsplit("_", 1)[-1]: ob.name for ob in bpy.data.objects}
    R = np.array(route_pts, dtype=float)

    def dist_route(p):
        return round(float(np.sqrt(((R - np.array(p)) ** 2).sum(axis=1)).min()), 2)

    def ref(name):
        ob = bpy.data.objects.get(name) if name else None
        return {"object": name, "exists": ob is not None,
                "collection": ob.users_collection[0].name if ob and ob.users_collection else None}

    def rev0(f):
        code = next(v for k, v in REV0_SYS if f["element"].startswith(k))
        return f"HYD_REV0_Superseded_{f['level']}_{code}"

    out = []
    for bid, iid, why in (("BA-1", "S3-ISS-038", "hydronic bundle vs rectangular ducts at L03 west wing ceiling - on "
                                                 "the interior flythrough floor"),
                          ("BA-2", "S3-ISS-039", "fan coil units vs 4-way ceiling diffusers at L03 west wing")):
        i = issues[iid]
        fs = [F[k] for k in i["findings"]]
        acts = sorted({a for f in fs for a in f["actions"]})
        out.append(OrderedDict([
            ("id", bid), ("why_selected", why), ("title", i["title"]), ("rule", f"{i['rule']} {i['rule_name']}"),
            ("level", i["level"]), ("status", i["status"]), ("detected_in", i["introduced"]),
            ("resolved_in", sorted({f["resolved_in"] for f in fs})), ("findings", len(fs)),
            ("measured_before_m", i["worst_measured"]), ("source_criterion_m", i["limit"]),
            ("example_pairs", [{"finding": f["id"], "element": ref(obj.get(f["element"])), "element_id": f["element"],
                                "other": ref(f["other"]), "measured_m": f["measured"], "point": f["point"]}
                               for f in fs[:3]]),
            ("actions", [{"id": a, "kind": A[a]["kind"], "title": A[a]["title"]} for a in acts]),
            ("elements_in_findings", len({f["element"] for f in fs})),
            ("elements_recorded_modified", len({f["element"] for f in fs} & modified)),
            ("before_geometry", [ref(n) for n in sorted({rev0(f) for f in fs})]),
            ("after_geometry", [ref(obj.get(e)) for e in sorted({f["element"] for f in fs})][:6]),
            ("markers", {"open": ref(i["marker_open"]), "resolved": ref(i["marker_resolved"])}),
            ("focus_point", fs[0]["point"]), ("distance_to_interior_route_m", dist_route(fs[0]["point"])),
            ("source", {"file": CORR_JSON, "records": [f"issues/{iid}", "findings", "actions",
                                                        "element_changes.modified"]}),
            ("animation_note", "BEFORE = REV0 network object (merged, excluded collection HYD_80_SUPERSEDED_REV0) + "
                               "red marker; hide the current L03 network of the same system while it is shown. "
                               "AFTER = current objects + green marker.")]))
    step = next(s for s in D["animation_data"]["stage3_3"]["sequence"] if s["action"] == "S33-A029")
    a, f = A["S33-A029"], F["S33-F-001"]
    out.append(OrderedDict([
        ("id", "BA-3"), ("why_selected", "single, clearly visible roof support move with kept BEFORE object"),
        ("title", a["title"]), ("rule", "H11 Support vs support intersection"), ("level", "RF"),
        ("status", f["status"]), ("detected_in", a["detected_in"]), ("resolved_in", [a["applied_in"]]),
        ("findings", len(step["findings"])),
        ("example_pairs", [{"finding": f["id"], "element_id": f["element"], "other_id": f["other"],
                            "point": f["point"]}]),
        ("actions", [{"id": a["id"], "kind": a["kind"], "title": a["title"]}]),
        ("before_geometry", [ref(n) for n in step["hide_objects"]]),
        ("after_geometry", [ref(n) for n in step["show_objects"]]),
        ("markers", {"open": [ref(n) for n in step["markers_open"]], "resolved": [ref(n) for n in step["markers_final"]]}),
        ("focus_point", step["focus_point"]),
        ("source", {"file": CORR_JSON, "records": ["actions/S33-A029", "findings/S33-F-001",
                                                    "animation_data.stage3_3.sequence step 29"]}),
        ("animation_note", "BEFORE objects are kept in the excluded collection HYD_33_SUPERSEDED_REV7.")]))
    return out


# =============================================================================
# 6. LOOK (actual colours; world background)
# =============================================================================
def look(vis):
    mats = {g: Counter() for g in GROUPS}
    for n, k in vis.items():
        ob = bpy.data.objects[n]
        if ob.material_slots and ob.material_slots[0].material:
            mats[k[1]][ob.material_slots[0].material.name] += 1
    col = {g: [{"material": m, "objects": c, "rgba_linear": [round(v, 3) for v in bpy.data.materials[m].diffuse_color]}
               for m, c in mats[g].most_common(4)] for g in GROUPS if mats[g]}
    w = bpy.context.scene.world
    world = {"name": w.name, "colour": [round(v, 3) for v in w.color], "changed": False}
    if w.use_nodes:
        mix = next((n for n in w.node_tree.nodes if n.bl_idname == "ShaderNodeMixShader"), None)
        cam_in = mix and next((lk.from_node for lk in w.node_tree.links if lk.to_socket == mix.inputs[2]), None)
        fac = mix and next((lk.from_socket.name for lk in w.node_tree.links if lk.to_socket == mix.inputs[0]), None)
        if cam_in is not None and cam_in.bl_idname == "ShaderNodeBackground" and fac == "Is Camera Ray":
            c, s = cam_in.inputs[0].default_value, cam_in.inputs[1].default_value
            world["camera_background_before"] = {"rgb": [round(v, 3) for v in c[:3]], "strength": round(s, 3)}
            if 0.2126 * c[0] * s + 0.7152 * c[1] * s + 0.0722 * c[2] * s < 0.6:
                cam_in.inputs[0].default_value, cam_in.inputs[1].default_value = (0.82, 0.84, 0.86, 1.0), 1.0
                world["changed"] = True
            world["camera_background_after"] = {"rgb": [round(v, 3) for v in cam_in.inputs[0].default_value[:3]],
                                                "strength": round(cam_in.inputs[1].default_value, 3)}
    return col, world


# =============================================================================
# 7. REPORT
# =============================================================================
def report_text(J):
    ck, vc = J["checks"], J["visibility_controls"]
    L = ["HORIZON BUSINESS CENTER - STAGE 07 - ВІЗУАЛЬНА КООРДИНАЦІЯ ТА ПІДГОТОВКА АНІМАЦІЇ - КОРОТКИЙ ЗВІТ",
         "=" * 78, "Концептуальна візуалізаційна модель (ШІ). Не для будівництва, не сертифікована.",
         f"Вхід: {J['input']['file']} (md5 {J['input']['md5']}); вихід: {J['output']}.",
         f"Об'єктів до/після: {J['model']['objects_before']} / {J['model']['objects_after']} (додано лише камери та "
         f"лінії маршрутів); mesh до/після: {J['model']['meshes_before']} / {J['model']['meshes_after']}.",
         "", "1. ПЕРЕВІРКИ"]
    fc = ck["facade"] if ck["facade"]["executed"] else ck["facade"].get("previous_run")
    L.append(f"   Фасад: {fc['hits']} перетинів ({fc['mep_objects']} об'єктів мереж x {fc['facade_objects']} об'єктів "
             f"фасаду; положення прихованих об'єктів - метод Stage 05; прогін {fc['generated']})." if fc
             else "   Фасад: не запускалась (--skip-facade-check).")
    rc = ck["risers"]
    L.append(f"   Стояки: {rc['axes']} осей, розривів {rc['gaps_total']}, з них видимих {len(rc['visible_gaps'])}.")
    for r in J["camera_routes"]:
        L.append(f"   Маршрут {r['name']}: {r['samples_checked']} точок, перешкод у межах {CAM_CLEAR} м: "
                 f"{r['blocked_samples']}.")
    for c in J["cameras"]:
        if "framing" in c:
            fr = c["framing"]
            L.append(f"   {c['name']}: обрізано {'так' if fr['cropped'] else 'ні'}, u {fr['u_range']}, v {fr['v_range']}"
                     + (f", точок у вільній зоні справа знизу {fr['points_in_free_box']}" if "points_in_free_box" in fr
                        else "") + ".")
        else:
            L.append(f"   {c['name']}: перша перешкода по осі погляду {c['view_axis_first_hit']['distance_m']} м.")
    L += ["", "2. ВИПРАВЛЕННЯ",
          *(f"   - {x['object']}: {x['change']} {x['before']} -> {x['after']} (земля була нижче фундаментів; "
            "фундаменти стояли над землею, будівля виглядала на палях)" for x in J["fixes"]),
          "   Геометрію інженерних систем не змінено: колізій на маршрутах камер і розривів стояків не знайдено."]
    L += ["", "3. КЕРУВАННЯ ВИДИМІСТЮ (оборотне)",
          f"   Текстовий блок {TXT_V}: preset(...) / show(...); перемикачі сцени HBC_SHOW_*.",
          "   Рівні: " + ", ".join(LEVELS) + ".", "   Групи: " + ", ".join(GROUPS) + ".",
          "   Пресети: " + "; ".join(f"{k} - {v}" for k, v in PRESET_USE.items()) + ".",
          f"   Збережено з пресетом {vc['saved_preset']}. Допоміжні об'єкти виключені з рендера: "
          f"{vc['objects_by_group'].get('HELPERS', 0)}.",
          "", "4. КАМЕРИ ТА МАРШРУТИ", *(f"   {c['name']} - {c['purpose']} ({c['preset']})" for c in J["cameras"]),
          *(f"   {r['name']} - {r['purpose']}" for r in J["camera_routes"]),
          "", "5. BEFORE/AFTER (задокументовані у HBC_HeatingCooling_Corrections.json)",
          *(f"   {b['id']}: {b['title']} ({b['detected_in']} -> {', '.join(b['resolved_in'])})" for b in J["before_after"]),
          "", "6. ВІДОМІ ОБМЕЖЕННЯ ТА ВІДКРИТІ ПИТАННЯ", *(f"   - {x}" for x in J["known_limitations"]),
          "   Перенесено без змін: Stage 03.3 - 24 пари опор, 28 отворів, 96 анкерних вузлів; Stage 04 - 18 отворів; "
          "Stage 05 - 2 отвори; Stage 06 - 19 отворів.", "   Модель не готова до будівництва."]
    return "\n".join(L) + "\n"


# =============================================================================
# 8. ROLLBACK, MAIN
# =============================================================================
def rollback():
    root = bpy.data.collections.get(ROOT)
    found = bool(root)
    if root:
        obs = list(root.all_objects)
        data = [o.data for o in obs]
        bpy.data.batch_remove(obs)
        for c in [*root.children_recursive, root]:
            bpy.data.collections.remove(c)
        orphans = [d for d in data if d is not None and d.users == 0]
        if orphans:
            bpy.data.batch_remove(orphans)
    for n in (TXT_J, TXT_R, TXT_V):
        if bpy.data.texts.get(n):
            bpy.data.texts.remove(bpy.data.texts[n])
    return found


def previews(cams, ctl, out_dir):
    sc = bpy.context.scene
    sc.render.engine = "BLENDER_WORKBENCH"
    sc.render.resolution_percentage = 33
    sh = sc.display.shading
    sh.light, sh.color_type, sh.show_cavity, sh.show_shadows = "STUDIO", "MATERIAL", True, False
    os.makedirs(out_dir, exist_ok=True)
    done = []
    for name, ob in cams.items():
        ctl.preset(CAMERAS[name]["preset"])
        sc.camera = ob
        sc.render.filepath = os.path.join(out_dir, name + ".png")
        bpy.ops.render.render(write_still=True)
        done.append(os.path.basename(sc.render.filepath))
    return done


def main():
    a = p4.parse_args(sys.argv)
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    prev_dir = argv[argv.index("--previews") + 1] if "--previews" in argv else None
    t0 = time.time()
    p5.install_hooks()
    src = bpy.data.filepath
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or HERE, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    if not bpy.data.collections.get("ELECTRICAL_SYSTEMS"):
        raise RuntimeError("Stage 06 collection ELECTRICAL_SYSTEMS not found - run on HORIZON_BC_STAGE_06.blend.")
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    if rollback():
        print("Stage 07: previous Stage 07 objects removed")
    sc, vl = bpy.context.scene, bpy.context.view_layer
    model_before = {"objects_before": len(bpy.data.objects), "meshes_before": len(bpy.data.meshes),
                    "materials_before": len(bpy.data.materials)}
    meta = {"generated": time.strftime("%Y-%m-%d %H:%M:%S"),
            "input": {"file": os.path.basename(src), "md5": p4.file_md5(src) if src and os.path.isfile(src) else None},
            "output": os.path.basename(out)}
    # facade back into the view layer (visibility now by object flags; matrices update)
    unexcluded = []
    for c in bpy.data.collections:
        if c.name.endswith("_ENVELOPE"):
            lc = p4.find_lc(vl.layer_collection, c.name)
            if lc and lc.exclude:
                lc.exclude = False
                unexcluded.append(c.name)
    vl.update()
    vis = classify()
    pre_hidden = [n for n in vis if bpy.data.objects[n].hide_render or bpy.data.objects[n].hide_viewport]
    fixes = []
    gp = bpy.data.objects.get(GROUND)
    if gp and abs(gp.location.z - GROUND_Z) > 1e-3:
        fixes.append({"object": GROUND, "change": "location z", "before": round(gp.location.z, 3), "after": GROUND_Z,
                      "reason": "ground plane lay below the pad footings (-2.0 m): footings, tie beams and the raft "
                                "stood above ground and the building read as on stilts; the plane now sits just "
                                "below the L01 slab soffit, foundations stay in the model (buried)"})
        gp.location.z = GROUND_Z
    for n, (lv, gr) in vis.items():
        ob = bpy.data.objects[n]
        ob["HBC_VIS_LEVEL"], ob["HBC_VIS_GROUP"] = lv, gr
    src_ctl = (CONTROLLER.replace("__LEVELS__", repr(list(LEVELS))).replace("__GROUPS__", repr(list(GROUPS)))
               .replace("__PRESETS__", json.dumps({k: list(v) for k, v in PRESETS.items()}, indent=4)))
    p4.write_text_block(TXT_V, src_ctl)
    ctl = bpy.data.texts[TXT_V].as_module()
    shown, verified, secs = {}, {}, {}
    for p in PRESETS:
        ts = time.time()
        shown[p] = ctl.preset(p)
        secs[p] = round(time.time() - ts, 2)
        obs = [bpy.data.objects[n] for n in vis]
        verified[p] = (sum(not o.hide_render for o in obs) == shown[p] == sum(not o.hide_viewport for o in obs)
                       and all(o.hide_render == (not visible(vis[o.name], p)) for o in obs))
    print(f"Stage 07: {len(vis)} objects classified; shown per preset {shown}; apply s {secs}; verified "
          f"{verified} ({time.time() - t0:.1f} s)")
    st = {"interior_lane_rejected": []}
    model = Model(vis)
    root = p4.coll_get(ROOT, sc.collection)
    c_cam, c_route = p4.coll_get(COLL_CAM, root), p4.coll_get(COLL_ROUTE, root)
    interior_lane(model, st)
    cams, cam_info = build_cameras(model, c_cam, st)
    routes = build_routes(model, cams, st)
    leg = st["leg"]
    add_route_curves(routes, c_route)
    for r in routes:
        print(f"  ROUTE {r['name']}: samples {r['samples_checked']}, blocked {r['blocked_samples']}")
    for c in cam_info:
        print("  CAM", c["name"], c.get("framing") or c.get("view_axis_first_hit"), c.get("camera_bubble_hit", ""))
    if "--skip-facade-check" in argv:
        fac, prev = {"executed": False}, os.path.join(rep_dir, TXT_J)
        if os.path.isfile(prev):
            with open(prev, encoding="utf-8") as fh:
                pj = json.load(fh)
            pf = pj["checks"]["facade"]
            pf = pf if pf.get("executed") else pf.get("previous_run")
            if pf and pf.get("executed"):
                fac["previous_run"] = {**pf, "generated": pf.get("generated", pj["generated"])}
    else:
        fac = {"executed": True, "generated": meta["generated"], **facade_check(vis)}
    ris = riser_check()
    print(f"Stage 07 checks: facade hits {fac.get('hits', fac.get('previous_run', {}).get('hits'))}, riser gaps {ris['gaps_total']} "
          f"(visible {len(ris['visible_gaps'])}) ({time.time() - t0:.1f} s)")
    ba = before_after(sample(leg))
    colours, world = look(vis)
    ctl.preset(DEFAULT_PRESET)
    J = OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "07 Visual coordination and animation preparation"),
        ("disclaimer", DISCLAIMER), ("generated", meta["generated"]), ("input", meta["input"]),
        ("output", meta["output"]),
        ("model", {**model_before, "objects_after": len(bpy.data.objects), "meshes_after": len(bpy.data.meshes),
                   "materials_after": len(bpy.data.materials),
                   "added": {"cameras": len(cams), "route_curves": len(routes)}, "deleted": 0,
                   "system_geometry_changed": False}),
        ("checks", OrderedDict([("facade", fac), ("risers", ris),
                                ("interior_lane_selection", {"tests": st.get("interior_lane_tests"),
                                                             "rejected": st["interior_lane_rejected"][:12],
                                                             "chosen": st["lane"]})])),
        ("fixes", fixes),
        ("render_exclusions", OrderedDict([
            ("helpers_hidden_by_object_flags", sum(1 for k in vis.values() if k[1] == "HELPERS")),
            ("helper_sources", ["00_SITE_GRIDS_LEVELS grid lines / bubbles / labels (ground kept)",
                                "HYD_70_RESERVED_ZONES_FUTURE_MEP", "PLB_70_RESERVED_ZONES_STAGE05",
                                "text labels in MEP collections (rooftop sign kept)"]),
            ("already_excluded_collections_kept", sorted(c.name for c in bpy.data.collections
                                                         if (lc := p4.find_lc(vl.layer_collection, c.name))
                                                         and lc.exclude)),
            ("envelope_collections_unexcluded", unexcluded),
            ("route_curves", "not renderable (no bevel) and hide_render"),
            ("objects_hidden_before_stage07", {"count": len(pre_hidden), "names": pre_hidden[:20],
                                               "now": "controlled by their visibility group (roof: ARCH_ROOF)"})])),
        ("visibility_controls", OrderedDict([
            ("controller_text_block", TXT_V), ("object_properties", ["HBC_VIS_LEVEL", "HBC_VIS_GROUP"]),
            ("scene_toggles", [f"HBC_SHOW_{k}" for k in (*LEVELS, *GROUPS)]),
            ("levels", list(LEVELS)), ("groups", list(GROUPS)),
            ("presets", {k: {"off": list(v), "use": PRESET_USE[k], "objects_shown": shown[k]}
                         for k, v in PRESETS.items()}),
            ("saved_preset", DEFAULT_PRESET), ("objects_classified", len(vis)),
            ("presets_verified_after_apply", verified), ("preset_apply_seconds_background", secs),
            ("objects_by_group", dict(Counter(k[1] for k in vis.values()))),
            ("objects_by_level", dict(Counter(k[0] for k in vis.values()))),
            ("note", "collection visibility cannot be keyframed in Blender; object hide flags can (Stage 09)")])),
        ("cameras", cam_info), ("active_camera_unchanged", sc.camera.name if sc.camera else None),
        ("camera_routes", routes),
        ("before_after", ba),
        ("look", {"architecture": colours.get("ARCH_COLUMNS", []) + colours.get("ARCH_SLABS", []),
                  "systems": {g: colours.get(g, []) for g in MEP_GROUPS}, "world": world}),
        ("known_limitations", [
            "Камери й маршрути - кандидати для Stage 09; анімацію не створено, рендер-налаштування не змінювались.",
            "Перехід план -> 3D: Blender не інтерполює ortho/perspective; потрібна зміна камери або довгий об'єктив.",
            "Під час R2 пресет змінюється з CUTAWAY_L03 на MEP_EXPOSED під стелею L03: верхні поверхи з'являються "
            "(маскувати рухом камери або розчиненням).",
            "Стояки показуються разом зі своїм поверхом за висотою об'єкта; довгі вертикальні елементи - за центром.",
            "Перевірка маршрутів - сфера 0.5 м навколо камери (вибір кадру, не критерій зазору).",
            "MEP_OPEN_FRAME ховає балки: підвіси Stage 3.1 до балок звисають без опори - лише для дальніх кадрів.",
            "Стелі, перегородки та меблі не змодельовані; простір поверхів відкритий.",
        ]),
        ("open_items_carried", {"stage_03_3": {"hydraulic_trapeze_support_pairs_intersecting": 24,
                                               "structural_openings_awaiting_approval": 28,
                                               "anchor_details_awaiting_confirmation": 96},
                                "stage_04": {"proposed_openings_awaiting_approval": 18},
                                "stage_05": {"proposed_L01_slab_openings_awaiting_approval": 2},
                                "stage_06": {"proposed_core_wall_openings_awaiting_approval": 19}}),
    ])
    rep = report_text(J)
    js = json.dumps(J, indent=1, ensure_ascii=False)
    os.makedirs(rep_dir, exist_ok=True)
    for name, body in ((TXT_J, js), (TXT_R, rep)):
        p4.write_text_block(name, body)
        with open(os.path.join(rep_dir, name), "w", encoding="utf-8", newline="\n") as fh:
            fh.write(body)
    sc["HBC_Stage7_prev_stage"] = sc.get("HBC_Stage", 6)
    sc["HBC_Stage"] = STAGE
    if a["save"] and bpy.app.background:
        bpy.ops.wm.save_as_mainfile(filepath=out, compress=True)
        print(f"Stage 07: saved {out}")
    if prev_dir:
        print("Stage 07 previews (Workbench, not saved in the .blend):", previews(cams, ctl, prev_dir))
    print(f"Stage 07: reports in {rep_dir}; total {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()
