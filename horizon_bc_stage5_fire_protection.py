"""
HORIZON BUSINESS CENTER - STAGE 05 - FIRE PROTECTION AND SPRINKLERS (visualization model)
=========================================================================================
AI-assisted conceptual BIM/MEP visualization for a 40-second presentation.
NOT construction documentation and NOT a sprinkler design: no hydraulic calculation,
nominal pipe sizes, indicative head layout (2.8 x 2.8 m grid). Not certified.

Continues HORIZON_BC_STAGE_04.blend. Nothing of Stages 01-04 is edited: new objects carry
HBC_Stage = 5 and live under FIRE_PROTECTION_SYSTEMS. Reuses the Stage 04 geometry kernel
(horizon_bc_stage4_plumbing.py: Geo, route, fittings, materials, clash check).

Run (Blender 5.3.1, background, no render):
    blender -b HORIZON_BC_STAGE_04.blend -P horizon_bc_stage5_fire_protection.py --
            --out <dir>/HORIZON_BC_STAGE_05.blend [--reports <dir>] [--no-save]

Layout (west half written, east half mirrored x' = 58.8 - x; wing quadrants also y' = 67.2 - y)
* Wing-tip sprinkler risers DN150 in the Stage 3 reserve RSV-FP-RISER (4 risers); on every
  floor a floor control valve set and a DN100 main through the existing high-level riser
  opening into the Stage 3 reserved lane RSV-FP-MAIN (x 10.0-10.5) in the ceiling void.
* Core sprinkler risers DN150 in the Stage 4 fire-protection reserve of shafts PLB-W / PLB-E;
  on every floor a DN65 feed through the existing PLB opening to a cross main in the link.
* Pendent sprinklers on a 2.8 m grid at ceiling level (ceiling = beam soffit - 0.40),
  branch lines DN25/32 below the other services. Branch rows that meet obstacles are shifted
  (max 0.6 m) or shortened; omitted heads are counted, not hidden.
* Sprinkler pump room on L01 (west link): storage tank, duty + standby + jockey pumps, two
  wet alarm valve sets; risers connect to a below-ground ring main (by others).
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
p4 = importlib.import_module("horizon_bc_stage4_plumbing")
Geo = p4.Geo

# =============================================================================
# 0. CONFIGURATION
# =============================================================================
STAGE = 5
ROOT = "FIRE_PROTECTION_SYSTEMS"
DEFAULT_OUT = "HORIZON_BC_STAGE_05.blend"
REPORT_DIR = "HBC_Stage5_Reports"
TXT_Q, TXT_E, TXT_R = "HBC_FireProtection_Quantities.json", "HBC_FireProtection_Elements.json", \
    "HBC_Stage5_Report_UA.txt"
CAM_NAME = "CAM_FP_Review"
DISCLAIMER = ("AI-assisted conceptual visualization model - NOT for construction and not certified. "
              "No hydraulic calculation; pipe sizes and head layout are indicative.")

FP_SYSTEMS = OrderedDict([
    ("SPR", ("Sprinkler Pipework (wet)", (196, 22, 28), 0, "F-SPRN-PIPE")),
    ("FPM", ("Fire Pump Room Pipework", (150, 14, 20), 0, "F-SPRN-PUMP")),
    ("HEAD", ("Sprinkler Heads", None, 0, "F-SPRN-HEAD")),
    ("FEQ", ("Fire Protection Equipment", None, 0, "F-EQPM")),
    ("FSUP", ("Fire Protection Supports", None, 0, "F-HNGR")),
    ("FBWO", ("Proposed Builder's Work (Stage 05)", None, 0, "S-BWO-PROP")),
])
FP_OD = {15: 21.3, 25: 33.7, 32: 42.4, 40: 48.3, 50: 60.3, 65: 76.1, 100: 114.3, 150: 168.3}

# local coordinates (wing quadrant SW / west side)
R_X, R_Y = 14.17, 2.52                 # wing-tip riser (RSV-FP-RISER 13.96-14.38 x 2.26-2.78)
LANE_X = 10.25                         # RSV-FP-MAIN 10.0-10.5, y 9.6-27.9
WALL_RISER_E = 14.40                   # inner face of the riser east wall
C_X, C_Y = 27.20, 39.00                # core riser (Stage 4 FP reserve 26.55-29.20 x 37.85-39.15)
WALL_CORE_N = 39.20
HEAD_X_WING = (1.4, 4.2, 7.0, 9.8, 12.6, 15.4)
HEAD_X_SOUTH = (1.4, 4.2, 7.0)
HEAD_X_LINK = (18.2, 21.0, 23.8)
ROWS_LANE = (9.8, 12.6, 15.4, 18.2, 21.0, 23.8, 26.6)
ROWS_SOUTH = (1.4, 4.2, 7.0)
ROWS_CROSS = (29.4, 32.2, 35.0, 37.8)                  # side coordinates (link + wing centre)
Y_CROSS0 = 29.45                                       # cross main start (north of the core SA duct)
YC_CAND = (9.75, 9.95, 10.15)                          # riser-to-lane run (north of the RA duct crossing)
SPUR_CAND = [(x, dy) for dy in (0.17, 0.37) for x in (7.95, 7.65)]   # low DN40 spur below the RA duct
XC_CAND = (24.15, 22.60, 19.60)                         # link cross main
DZ_CAND = (0.0, 0.12)                                   # above the reserved lane level
DY = (0.0, 0.15, -0.15, 0.3, -0.3, 0.45, -0.45, 0.6, -0.6, 0.8, -0.8, 1.0, -1.0)
Z_BASE = -0.90
GRID = 8.4

QUADS = {"SW": (False, False), "NW": (False, True), "SE": (True, False), "NE": (True, True)}
SIDES = {"W": (False, False), "E": (True, False)}


# =============================================================================
# 1. KERNEL HOOKS (reuse Stage 04 functions with fire-protection sizes)
# =============================================================================
def install_hooks():
    if getattr(p4, "_fp_hooked", False):
        return
    for k, v in FP_SYSTEMS.items():
        p4.SYSTEMS[k] = v
    od0, st0 = p4.od, p4.size_txt

    def od(s, dn):
        return FP_OD[dn] / 1000.0 if s in FP_SYSTEMS else od0(s, dn)

    def size_txt(s, dn, outdoor=False):
        return f"DN{dn} ({FP_OD[dn]:g} mm) steel, red" if s in FP_SYSTEMS else st0(s, dn, outdoor)

    p4.od, p4.size_txt = od, size_txt
    p4.VALVE_LEN.update({"Butterfly Valve (Monitored)": (0.04, 0.45), "Flow Switch (Vane)": (0.04, 0.6),
                         "Alarm Valve (Wet)": (0.10, 1.4)})
    p4.VALVE_BODY.update({"Butterfly Valve (Monitored)": 1.12, "Flow Switch (Vane)": 1.06,
                          "Alarm Valve (Wet)": 1.35})
    p4.PREV_ROOTS["PLUMBING_SYSTEMS"] = "PLB"
    collect0 = p4.collect_obstacles

    def collect_obstacles():
        """Stage 04 filter; bounding boxes from loc/rot/scale (matrix_world is stale in excluded collections)."""
        res = collect0()
        for o in res:
            ob = bpy.data.objects[o["name"]]
            mw = world_matrix(ob)
            vs = [mw @ Vector(c) for c in ob.bound_box]
            o["bb"] = [min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs),
                       max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)]
        return res

    p4.collect_obstacles, p4.mesh_world = collect_obstacles, mesh_world
    p4._fp_hooked = True


def world_matrix(ob):
    m = ob.matrix_basis.copy()
    if ob.parent:
        m = world_matrix(ob.parent) @ ob.matrix_parent_inverse @ m
    return m


def mesh_world(ob):
    mw = world_matrix(ob)
    try:
        oe = ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
        me = oe.to_mesh()
    except (RuntimeError, ReferenceError):
        oe, me = None, None
    src = me if me is not None else ob.data
    src.calc_loop_triangles()
    vs = [mw @ v.co for v in src.vertices]
    tris = [tuple(t.vertices) for t in src.loop_triangles]
    if me is not None:
        oe.to_mesh_clear()
    return vs, tris


def ro(dn):
    return FP_OD[dn] / 2000.0


class Site(p4.Site):
    def __init__(self):
        super().__init__()
        self.cols = json.loads(bpy.data.texts["HBC_DesignData.json"].as_string())["structure"]["columns_by_level"]

    def lv(self, code):
        zn = self.next_z[code]
        ceil = zn - 1.10
        return {"code": code, "F": next(x["elevation"] for x in self.occ if x["code"] == code), "zn": zn,
                "ss": zn - 0.25, "ceil": ceil, "zf": ceil + 0.11, "zb": ceil + 0.03, "zc": zn - 0.55}


# =============================================================================
# 2. OBSTACLES (Stages 01-04, physical objects only) + candidate testing
# =============================================================================
class Obstacles:
    def __init__(self):
        self.obs = p4.collect_obstacles()
        self.gh = p4.GridHash(2.0)
        for i, o in enumerate(self.obs):
            self.gh.insert(i, o["bb"])
        self.tests = 0

    def hit(self, geo, mir):
        g = geo.mirrored(*mir) if any(mir) else geo
        bb = g.bbox()
        self.tests += 1
        cand = [self.obs[i] for i in self.gh.query(bb) if p4.aabb_hit(self.obs[i]["bb"], bb)]
        if not cand:
            return None
        tb = BVHTree.FromPolygons(g.v, g.f)
        for o in cand:
            if o["bvh"] is None:
                vs, tris = p4.mesh_world(bpy.data.objects[o["name"]])
                o["bvh"] = BVHTree.FromPolygons(vs, tris) if tris else False
            if o["bvh"] and tb.overlap(o["bvh"]):
                return o["name"]
        return None


def poly_geo(pts, r):
    g = Geo()
    for a, b in zip(pts, pts[1:], strict=False):
        g.cyl(a, b, r, "T", seg=10)
    return g


def head_geo(g, x, y, z_top, ceil):
    g.cyl((x, y, z_top), (x, y, ceil + 0.004), 0.0107, "I:SPR", seg=8)
    g.cyl((x, y, ceil - 0.002), (x, y, ceil + 0.004), 0.036, "ESC", seg=12)
    g.cyl((x, y, ceil - 0.030), (x, y, ceil - 0.002), 0.011, "HEAD", seg=8)
    g.cyl((x, y, ceil - 0.026), (x, y, ceil - 0.012), 0.004, "BULB", seg=6)
    g.cyl((x, y, ceil - 0.040), (x, y, ceil - 0.033), 0.019, "HEAD", seg=10)


def near_grid(v, tol):
    return abs(v / GRID - round(v / GRID)) * GRID < tol


# =============================================================================
# 3. BRANCH ROWS (router: shift / shorten around obstacles)
# =============================================================================
def plan_row(obs, mir, y0, x_feed, heads, z, ceil, y_min=-1e9, y_max=1e9):
    rr = ro(32)
    best = None
    for dy in DY:
        y = y0 + dy
        if not (y_min <= y <= y_max):
            continue
        served, hits = [], []
        for side in (sorted((h for h in heads if h < x_feed), reverse=True), sorted(h for h in heads if h > x_feed)):
            prev = x_feed
            for hx in side:
                end = hx + (0.15 if hx > x_feed else -0.15)
                g = poly_geo([(prev, y, z), (end, y, z)], rr)
                head_geo(g, hx, y, z - rr * 0.9, ceil)
                h = obs.hit(g, mir)
                if h:
                    hits.append(h)
                    break
                served.append(hx)
                prev = end
        score = (len(served), -abs(dy))
        if best is None or score > best[0]:
            best = (score, dy, sorted(served), hits)
        if len(served) == len(heads):
            break
    return best[1], best[2], best[3]


def build_row(pl, obs, st, zone, mir, lv, y, x_feed, served, z_main, r_main, row_net, main_net, side_feed=False):
    """Branch line assembly (pipe + head tees + feed nipple + caps) and its sprinkler heads."""
    if not served:
        return
    z, ceil = lv["zb"], lv["ceil"]
    dn = 32 if len(served) > 4 else 25
    r = ro(dn)
    xa = min(min(served) - 0.15, x_feed)
    xb = max(max(served) + 0.15, x_feed - (r_main + 0.015 if side_feed else 0.0))
    g = Geo()
    g.cyl((xa, y, z), (xb, y, z), r, "I:SPR")
    for hx in served:
        g.cyl((hx - 0.03, y, z), (hx + 0.03, y, z), r * 1.15 + 0.002, "I:SPR")
    if not side_feed:
        g.cyl((x_feed - 0.035, y, z), (x_feed + 0.035, y, z), r * 1.15 + 0.002, "I:SPR")
        g.cyl((x_feed, y, z), (x_feed, y, z_main - r_main * 0.9), r, "I:SPR")
    caps = 0
    for xe in (xa, xb):
        if abs(xe - x_feed) > 0.2:
            g.cyl((xe - 0.012, y, z), (xe + 0.012, y, z), r * 1.12 + 0.002, "V:SPR")
            caps += 1
    pl.add("Sprinkler Branch Line", "Pipe Assembly", "SPR", g, zone, mir, "BRANCH", p4.size_txt("SPR", dn), dn,
           length=xb - xa + (z_main - z), links=(row_net, main_net), phase="BRANCHES", level=lv["code"],
           extra={"tees": len(served) + 1, "caps": caps, "heads": len(served)},
           path=[(xa, y, z), (xb, y, z)])
    for hx in served:
        hg = Geo()
        head_geo(hg, hx, y, z - r * 0.9, ceil)
        pl.add("Sprinkler Head (Pendent, K80, 68 C)", "Sprinkler", "HEAD", hg, zone, mir, "HEAD", "DN15 K80",
               15, links=(row_net,), phase="SPRINKLERS", level=lv["code"])
    # hangers: every second head interval
    xs = sorted(served + [x_feed])
    for k in range(0, len(xs) - 1, 2):
        xm = 0.5 * (xs[k] + xs[k + 1])
        hanger(pl, obs, st, zone, mir, lv, (xm, y, z), r, (1, 0, 0), row_net, "SUP")


def hanger(pl, obs, st, zone, mir, lv, p, r, axis, net, coll, shifts=(0.0, 0.3, -0.3, 0.6, -0.6)):
    ax = Vector(axis)
    for s in shifts:
        c = Vector(p) + ax * s
        if (abs(ax.y) > 0.5 and near_grid(c.y, 0.45)) or (abs(ax.x) > 0.5 and near_grid(c.x, 0.45)):
            continue
        g = Geo()
        g.ring(c, ax, r + 0.004, 0.025, "SUP_DARK")
        g.cyl((c.x, c.y, c.z + r + 0.004), (c.x, c.y, lv["ss"] - 0.012), 0.005, "SUP_DARK", seg=6)
        g.box(c.x - 0.035, c.x + 0.035, c.y - 0.035, c.y + 0.035, lv["ss"] - 0.012, lv["ss"] - 0.002, "SUP")
        if obs.hit(g, mir) is None:
            pl.add("Pipe Hanger (Rod + Clevis)", "Pipe Support", "FSUP", g, zone, mir, coll, links=(net,),
                   phase="SUPPORTS", level=lv["code"])
            st["hangers"] += 1
            return
    st["hangers_skipped"] += 1


def main_hangers(pl, obs, st, zone, mir, lv, a, b, r, net, avoid, step=3.0):
    a, b = Vector(a), Vector(b)
    length = (b - a).length
    if length < 0.8:
        return
    u = (b - a) / length
    n = max(1, math.ceil((length - 0.6) / step))
    for j in range(n):
        p = a + u * (0.3 + (length - 0.6) * (j + 0.5) / n)
        if any((p - Vector(q)).length < 0.25 for q in avoid):
            p = p + u * 0.3
        hanger(pl, obs, st, zone, mir, lv, tuple(p), r, tuple(u), net, "SUP")


# =============================================================================
# 4. NETWORK BUILDERS
# =============================================================================
def riser_bracket(pl, zone, mir, p, r, wall_axis, wall, net, code):
    x, y, z = p
    g = Geo()
    g.ring((x, y, z), (0, 0, 1), r + 0.005, 0.035, "SUP_DARK")
    if wall_axis == "x":
        g.box(x + r + 0.005, wall - 0.002, y - 0.02, y + 0.02, z - 0.02, z + 0.02, "SUP")
    else:
        g.box(x - 0.02, x + 0.02, y + r + 0.005, wall - 0.002, z - 0.02, z + 0.02, "SUP")
    pl.add("Riser Bracket (Channel + Clamp)", "Pipe Support", "FSUP", g, zone, mir, "RISER_SUP", links=(net,),
           phase="RISERS", level=code)


def build_riser(pl, site, zone, mir, x, y, tee_dir, z_of, wall_axis, wall, typ):
    net = f"SPR-{zone}-RISER"
    codes = [lv["code"] for lv in site.occ]
    items = [("valve", (x, y, -0.45), "Butterfly Valve (Monitored)")]
    items += [("tee", (x, y, z_of(c)), tee_dir, "SPR", 100 if typ == "wing" else 65, f"SPR-{zone}-{c}")
              for c in codes]
    z_top = z_of(codes[-1]) + 0.35
    p4.route(pl, [(x, y, Z_BASE), (x, y, z_top)], "SPR", 150, net, "RISER", mir, zone, items, phase="RISERS")
    p4.end_piece(pl, (x, y, Z_BASE), (0, 0, -1), "SPR", 150, net, "RISER", mir, zone,
                 "Capped Connection (below-ground fire main by others)", "RISERS")
    p4.end_piece(pl, (x, y, z_top), (0, 0, 1), "SPR", 150, net, "RISER", mir, zone,
                 "Drain Valve (Riser Top Vent / Test)", "RISERS")
    for lv in site.occ:
        riser_bracket(pl, zone, mir, (x, y, lv["elevation"] + 1.0), ro(150), wall_axis, wall, net, lv["code"])
    return net


def choose(cands, test):
    """First clash-free candidate, else the one with the fewest hits; returns (cand, hits)."""
    best = None
    for c in cands:
        h = test(c)
        if not h:
            return c, []
        if best is None or len(h) < len(best[1]):
            best = (c, h)
    return best


def build_quad(pl, obs, site, q, st):
    mir = QUADS[q]
    conn = {}
    for lv0 in site.occ:
        lv = site.lv(lv0["code"])
        zf = lv["zf"]

        def t_conn(yc, zf=zf):
            pts = [tuple(p4.stub_end("SPR", 150, (R_X, R_Y, zf), (0, 1, 0))), (R_X, yc, zf), (LANE_X, yc, zf),
                   (LANE_X, yc + 0.6, zf)]
            h = obs.hit(poly_geo(pts, ro(100)), mir)
            return [h] if h else []

        yc, hc = choose(YC_CAND, t_conn)
        conn[lv["code"]] = yc
        st["decisions"].append({"zone": q, "level": lv["code"], "item": "riser-lane connection y", "value": yc,
                                "clash_free": not hc, "first_hit": hc[0] if hc else None})
    build_riser(pl, site, q, mir, R_X, R_Y, (0, 1, 0), lambda c: site.lv(c)["zf"], "x", WALL_RISER_E, "wing")
    for lv0 in site.occ:
        lv = site.lv(lv0["code"])
        code, zf, zb, ceil = lv["code"], lv["zf"], lv["zb"], lv["ceil"]
        yc = conn[code]
        net = f"SPR-{q}-{code}"
        p0 = p4.stub_end("SPR", 150, (R_X, R_Y, zf), (0, 1, 0))

        def spur_pts(c, y_end, zf=zf, zb=zb, yc=yc):
            x, dy = c
            y = yc + dy
            return [(LANE_X - ro(100) - 0.015, y, zf), (LANE_X - 0.15, y, zf), (LANE_X - 0.30, y, zb), (x, y, zb),
                    (x, y_end, zb)]

        def t_spur(c, spur_pts=spur_pts):
            h = obs.hit(poly_geo(spur_pts(c, 1.25), ro(40)), mir)
            return [h] if h else []

        sp, hs = choose(SPUR_CAND, t_spur)
        sp_y = yc + sp[1]
        st["decisions"].append({"zone": q, "level": code, "item": "south spur (x, dy)", "value": list(sp),
                                "clash_free": not hs, "first_hit": hs[0] if hs else None})
        main_items, spur_items, avoid = [], [], []
        for y0 in ROWS_LANE:
            heads = HEAD_X_WING + (HEAD_X_LINK if y0 == ROWS_LANE[-1] else ())
            dy, served, hits = plan_row(obs, mir, y0, LANE_X, heads, zb, ceil, y_min=sp_y + 0.25)
            record_row(st, code, len(heads), served, hits)
            y = y0 + dy
            rn = f"{net}-R{y0:g}"
            if served:
                build_row(pl, obs, st, q, mir, lv, y, LANE_X, served, zf, ro(100), rn, net)
                main_items.append(("tee", (LANE_X, y, zf), (0, 0, -1), "SPR", 32 if len(served) > 4 else 25, rn))
                avoid.append((LANE_X, y, zf))
        for y0 in ROWS_SOUTH:
            dy, served, hits = plan_row(obs, mir, y0, sp[0], HEAD_X_SOUTH, zb, ceil, y_max=sp_y - 0.25)
            record_row(st, code, len(HEAD_X_SOUTH), served, hits)
            y = y0 + dy
            rn = f"{net}-S{y0:g}"
            if served:
                build_row(pl, obs, st, q, mir, lv, y, sp[0], served, zb, ro(40), rn, f"{net}-SPUR", side_feed=True)
                spur_items.append(("tee", (sp[0], y, zb), (-1, 0, 0), "SPR", 25, rn))
        y_end = max([it[1][1] for it in main_items] + [sp_y]) + 0.25
        main_items += [("valve", (R_X, 2.70, zf), "Butterfly Valve (Monitored)"),
                       ("valve", (R_X, 3.35, zf), "Flow Switch (Vane)")]
        if spur_items:
            main_items.append(("tee", (LANE_X, sp_y, zf), (-1, 0, 0), "SPR", 40, f"{net}-SPUR"))
        p4.route(pl, [p0, (R_X, yc, zf), (LANE_X, yc, zf), (LANE_X, y_end, zf)], "SPR", 100, net, "MAIN", mir, q,
                 main_items, phase="MAINS")
        p4.end_piece(pl, (LANE_X, y_end, zf), (0, 1, 0), "SPR", 100, net, "MAIN", mir, q, "End Cap", "MAINS")
        main_hangers(pl, obs, st, q, mir, lv, (R_X, 3.6, zf), (R_X, yc, zf), ro(100), net, [])
        main_hangers(pl, obs, st, q, mir, lv, (R_X, yc, zf), (LANE_X, yc, zf), ro(100), net, [])
        main_hangers(pl, obs, st, q, mir, lv, (LANE_X, yc, zf), (LANE_X, y_end, zf), ro(100), net, avoid)
        if spur_items:
            y_se = min([it[1][1] for it in spur_items] + [1.45]) - 0.2
            p4.route(pl, spur_pts(sp, y_se), "SPR", 40, f"{net}-SPUR", "MAIN", mir, q, spur_items, phase="MAINS")
            p4.end_piece(pl, (sp[0], y_se, zb), (0, -1, 0), "SPR", 40, f"{net}-SPUR", "MAIN", mir, q, "End Cap",
                         "MAINS")
            main_hangers(pl, obs, st, q, mir, lv, (sp[0], sp_y, zb), (sp[0], y_se, zb), ro(40), f"{net}-SPUR",
                         [it[1] for it in spur_items])

def build_side(pl, obs, site, side, st):
    mir = SIDES[side]
    rnet = build_riser(pl, site, side, mir, C_X, C_Y, (-1, 0, 0), lambda c: site.lv(c)["zc"], "y", WALL_CORE_N,
                       "core")
    for lv0 in site.occ:
        lv = site.lv(lv0["code"])
        code, zf, zb, ceil, zc = lv["code"], lv["zf"], lv["zb"], lv["ceil"], lv["zc"]
        net = f"SPR-{side}-{code}"
        p0 = p4.stub_end("SPR", 150, (C_X, C_Y, zc), (-1, 0, 0))

        def t_cross(c, p0=p0, zc=zc, zf=zf):
            x, dz = c
            g = poly_geo([tuple(p0), (x, C_Y, zc), (x, C_Y, zf + dz)], ro(65))
            g.cyl((x, Y_CROSS0, zf + dz), (x, C_Y + 0.25, zf + dz), ro(65), "T", seg=10)
            h = obs.hit(g, mir)
            return [h] if h else []

        (xc, dz), hx = choose([(x, d) for d in DZ_CAND for x in XC_CAND], t_cross)
        zm = zf + dz
        st["decisions"].append({"zone": side, "level": code, "item": "link cross main (x, dz)", "value": [xc, dz],
                                "clash_free": not hx, "first_hit": hx[0] if hx else None})
        items, avoid = [], [(xc, C_Y, zm)]
        for y0 in ROWS_CROSS:
            heads = HEAD_X_WING + HEAD_X_LINK
            dy, served, hits = plan_row(obs, mir, y0, xc, heads, zb, ceil, y_min=Y_CROSS0 + 0.2, y_max=C_Y - 0.25)
            record_row(st, code, len(heads), served, hits)
            y = y0 + dy
            rn = f"{net}-X{y0:g}"
            if served:
                build_row(pl, obs, st, side, mir, lv, y, xc, served, zm, ro(65), rn, net)
                items.append(("tee", (xc, y, zm), (0, 0, -1), "SPR", 32 if len(served) > 4 else 25, rn))
                avoid.append((xc, y, zm))
        y0c, y1c = Y_CROSS0, C_Y + 0.25
        items.append(("tee", (xc, C_Y, zm), (0, 0, 1), "SPR", 65, net))
        p4.route(pl, [(xc, y0c, zm), (xc, y1c, zm)], "SPR", 65, net, "MAIN", mir, side, items, phase="MAINS")
        for ye, d in ((y0c, (0, -1, 0)), (y1c, (0, 1, 0))):
            p4.end_piece(pl, (xc, ye, zm), d, "SPR", 65, net, "MAIN", mir, side, "End Cap", "MAINS")
        feed = [p0, (xc, C_Y, zc), p4.stub_end("SPR", 65, (xc, C_Y, zm), (0, 0, 1))]
        fitems = [("valve", (26.75, C_Y, zc), "Butterfly Valve (Monitored)"),
                  ("valve", (26.35, C_Y, zc), "Flow Switch (Vane)")]
        i0 = len(pl.els)
        p4.route(pl, feed, "SPR", 65, net, "MAIN", mir, side, fitems, phase="MAINS")
        for el in pl.els[i0:]:
            el["links"].add(rnet)
        main_hangers(pl, obs, st, side, mir, lv, (xc, y0c, zm), (xc, y1c, zm), ro(65), net, avoid)


def record_row(st, code, planned, served, hits):
    st["heads_planned"][code] += planned
    st["heads_placed"][code] += len(served)
    for h in hits:
        st["omitted_by"][h.split("_")[0] + "_" + h.split("_")[1] if "_" in h else h] += 1


# =============================================================================
# 5. PUMP ROOM (L01, west link) - simplified equipment
# =============================================================================
PUMPS = [("Fire Pump - Duty (Electric)", 18.8, 0.20, 0.22, 100), ("Fire Pump - Standby (Electric)", 20.0, 0.20,
         0.22, 100), ("Jockey Pump", 21.1, 0.08, 0.09, 25)]
ALARM_X = (23.0, 23.7)
Y_SUC, Y_P, Y_DIS, Z_SUC, Z_HDR = 28.30, 29.00, 29.55, 0.40, 1.45


def build_pump_room(pl, site):
    mir, z = (False, False), "W"
    g = Geo()
    g.box(17.80, 21.40, 25.90, 27.70, 0.15, 2.45, "TANK")
    for xr in (18.4, 19.0, 19.6, 20.2, 20.8):
        g.box(xr - 0.015, xr + 0.015, 25.885, 25.90, 0.15, 2.45, "TANK_RIB")
        g.box(xr - 0.015, xr + 0.015, 27.70, 27.715, 0.15, 2.45, "TANK_RIB")
    for yb in (26.05, 26.80, 27.55):
        g.box(17.75, 21.45, yb - 0.05, yb + 0.05, 0.003, 0.15, "STEEL")
    g.box(18.4, 19.0, 26.5, 27.1, 2.45, 2.49, "EQ_PANEL")
    pl.add("Sprinkler Water Storage Tank (Sectional)", "Mechanical Equipment", "FEQ", g, z, mir, "PUMP",
           "3.6 x 1.8 x 2.3 m", links=("FPM-SUC",), phase="PUMP_ROOM", level="L01")
    suc_items = [("valve", (18.2, 27.95, Z_SUC), "Butterfly Valve (Monitored)")]
    dis_items = []
    for k, (typ, px, rc, rm, dn) in enumerate(PUMPS, 1):
        g = Geo()
        big = dn > 25
        g.box(px - 0.32, px + 0.32, Y_P - 0.32, Y_P + 0.32, 0.003, 0.10, "STEEL")
        z1 = 0.62 if big else 0.50
        g.cyl((px, Y_P, 0.10), (px, Y_P, z1), rc, "V:FPM", seg=16)
        g.cyl((px, Y_P, z1), (px, Y_P, z1 + (0.62 if big else 0.34)), rm, "EQ_MOTOR", seg=16)
        g.cyl((px, Y_P, z1 + (0.62 if big else 0.34)), (px, Y_P, z1 + (0.68 if big else 0.38)), rm * 0.8, "EQ_DARK")
        pl.add(typ, "Mechanical Equipment", "FEQ", g, z, mir, "PUMP", f"DN{dn}", dn,
               links=(f"FPM-P{k}S", f"FPM-P{k}D"), phase="PUMP_ROOM", level="L01")
        suc_items.append(("tee", (px, Y_SUC, Z_SUC), (0, 1, 0), "FPM", dn, f"FPM-P{k}S"))
        dis_items.append(("tee", (px, Y_DIS, Z_HDR), (0, 0, -1), "FPM", dn, f"FPM-P{k}D"))
        p4.route(pl, [p4.stub_end("FPM", 150, (px, Y_SUC, Z_SUC), (0, 1, 0)), (px, Y_P - rc, Z_SUC)], "FPM", dn,
                 f"FPM-P{k}S", "PUMP", mir, z, phase="PUMP_ROOM")
        p4.route(pl, [(px, Y_P + rc, Z_SUC), (px, Y_DIS, Z_SUC), p4.stub_end("FPM", 150, (px, Y_DIS, Z_HDR),
                                                                              (0, 0, -1))],
                 "FPM", dn, f"FPM-P{k}D", "PUMP", mir, z,
                 [("valve", (px, Y_DIS, 0.80), "Check Valve"), ("valve", (px, Y_DIS, 1.10),
                                                                 "Butterfly Valve (Monitored)")],
                 phase="PUMP_ROOM")
    p4.route(pl, [(18.2, 27.70, Z_SUC), (18.2, Y_SUC, Z_SUC), (21.6, Y_SUC, Z_SUC)], "FPM", 150, "FPM-SUC", "PUMP",
             mir, z, suc_items, phase="PUMP_ROOM")
    p4.end_piece(pl, (21.6, Y_SUC, Z_SUC), (1, 0, 0), "FPM", 150, "FPM-SUC", "PUMP", mir, z, "End Cap", "PUMP_ROOM")
    for ax in ALARM_X:
        dis_items.append(("tee", (ax, Y_DIS, Z_HDR), (0, 0, -1), "FPM", 150, f"FPM-AV{ax:g}"))
    p4.route(pl, [(18.55, Y_DIS, Z_HDR), (23.95, Y_DIS, Z_HDR)], "FPM", 150, "FPM-HDR", "PUMP", mir, z, dis_items,
             phase="PUMP_ROOM")
    for xe, d in ((18.55, (-1, 0, 0)), (23.95, (1, 0, 0))):
        p4.end_piece(pl, (xe, Y_DIS, Z_HDR), d, "FPM", 150, "FPM-HDR", "PUMP", mir, z, "End Cap", "PUMP_ROOM")
    for ax in ALARM_X:
        anet = f"FPM-AV{ax:g}"
        p4.route(pl, [p4.stub_end("FPM", 150, (ax, Y_DIS, Z_HDR), (0, 0, -1)), (ax, Y_DIS, -0.30)], "FPM", 150, anet,
                 "PUMP", mir, z, [("valve", (ax, Y_DIS, 1.10), "Butterfly Valve (Monitored)"),
                                  ("valve", (ax, Y_DIS, 0.62), "Alarm Valve (Wet)")], phase="PUMP_ROOM")
        p4.end_piece(pl, (ax, Y_DIS, -0.30), (0, 0, -1), "FPM", 150, anet, "PUMP", mir, z,
                     "Capped Connection (below-ground ring main by others)", "PUMP_ROOM")
        g = Geo()
        g.box(ax - 0.12, ax + 0.12, Y_DIS + 0.12, Y_DIS + 0.20, 0.45, 0.80, "EQ_PANEL")
        g.cyl((ax, Y_DIS + 0.20, 1.30), (ax, Y_DIS + 0.24, 1.30), 0.10, "BRASS", seg=16)
        for zg in (0.95, 0.30):
            g.cyl((ax + 0.12, Y_DIS, zg), (ax + 0.20, Y_DIS, zg), 0.008, "STEEL", seg=6)
            g.cyl((ax + 0.20, Y_DIS - 0.04, zg), (ax + 0.20, Y_DIS + 0.04, zg), 0.035, "EQ_PANEL", seg=12)
        pl.add("Alarm Valve Trim (Gong, Gauges, Test)", "Pipe Accessory", "FPM", g, z, mir, "PUMP",
               links=(anet,), phase="PUMP_ROOM", level="L01")
        bwo = Geo()
        bwo.box(ax - 0.16, ax + 0.16, Y_DIS - 0.16, Y_DIS + 0.16, -0.35, 0.05, "BWO")
        pl.add("Proposed Opening - L01 Slab (Fire Main)", "Builder's Work (Proposed)", "FBWO", bwo, z, mir, "BWO",
               "0.32 x 0.32 m", extra={"purpose": "DN150 installation main to the below-ground ring main",
                                       "host": "L01_SLAB", "status": "proposed, awaiting approval"},
               phase="COORDINATION", level="L01")
    for typ, x0, x1 in (("Fire Pump Controller (Duty)", 18.5, 19.1), ("Fire Pump Controller (Standby)", 19.7, 20.3),
                        ("Jockey Pump Controller", 20.8, 21.2)):
        g = Geo()
        g.box(x0, x1, 30.25, 30.55, 0.30, 2.00, "EQ_PANEL")
        g.box(x0 + 0.05, x1 - 0.05, 30.24, 30.25, 1.30, 1.80, "EQ_DARK")
        for xl in (x0 + 0.04, x1 - 0.04):
            g.box(xl - 0.02, xl + 0.02, 30.38, 30.42, 0.003, 0.30, "STEEL")
        pl.add(typ, "Electrical Equipment", "FEQ", g, z, mir, "PUMP", phase="PUMP_ROOM", level="L01")
    for xs, zp, r, net in ((19.45, Z_HDR, ro(150), "FPM-HDR"), (22.35, Z_HDR, ro(150), "FPM-HDR"),
                           (19.45, Z_SUC, ro(150), "FPM-SUC"), (21.35, Z_SUC, ro(150), "FPM-SUC")):
        y = Y_DIS if zp == Z_HDR else Y_SUC
        g = Geo()
        g.box(xs - 0.06, xs + 0.06, y - 0.06, y + 0.06, 0.003, 0.015, "SUP")
        g.box(xs - 0.025, xs + 0.025, y - 0.025, y + 0.025, 0.015, zp - r - 0.03, "SUP")
        g.obox(Vector((xs, y, zp - r - 0.015)), Vector((0, 1, 0)), Vector((1, 0, 0)), 0.12, 0.025, 0.015, "SUP")
        g.ring((xs, y, zp), (1, 0, 0), r + 0.004, 0.03, "SUP_DARK")
        pl.add("Floor Pipe Stand", "Pipe Support", "FSUP", g, z, mir, "PUMP", links=(net,), phase="PUMP_ROOM",
               level="L01")


# =============================================================================
# 6. MATERIALS, COLLECTIONS, OBJECTS, CAMERA
# =============================================================================
def build_materials():
    M = {}
    mk = p4.make_material
    for s in ("SPR", "FPM"):
        rgb = p4.srgb(*FP_SYSTEMS[s][1])
        M["I:" + s] = mk(f"FP_{s}_Pipe", rgb, rough=0.38, metal=0.15)
        M["V:" + s] = mk(f"FP_{s}_Valve", tuple(c * 0.55 for c in rgb), rough=0.35, metal=0.4)
    for key, name, c, kw in (
            ("HEAD", "FP_Sprinkler_Brass", (196, 150, 70), {"rough": 0.25, "metal": 1.0}),
            ("ESC", "FP_Sprinkler_Escutcheon", (240, 240, 238), {"rough": 0.3}),
            ("BULB", "FP_Sprinkler_Bulb_68C", (230, 20, 20), {"rough": 0.1, "emit": 0.5}),
            ("BRASS", "FP_Alarm_Gong", (200, 160, 60), {"rough": 0.25, "metal": 1.0}),
            ("SUP", "FP_Support_Galvanised", (150, 154, 158), {"rough": 0.4, "metal": 0.6}),
            ("SUP_DARK", "FP_Support_Clamp", (70, 72, 76), {"rough": 0.5, "metal": 0.5}),
            ("STEEL", "FP_Steel", (120, 124, 130), {"rough": 0.35, "metal": 0.7}),
            ("HANDLE", "FP_Valve_Handle", (28, 30, 34), {"rough": 0.5}),
            ("TANK", "FP_Tank_Sectional", (178, 52, 48), {"rough": 0.55}),
            ("TANK_RIB", "FP_Tank_Rib", (140, 36, 34), {"rough": 0.55}),
            ("EQ_MOTOR", "FP_Pump_Motor", (40, 70, 130), {"rough": 0.45, "metal": 0.3}),
            ("EQ_DARK", "FP_Equipment_Dark", (40, 42, 46), {"rough": 0.5, "metal": 0.3}),
            ("EQ_PANEL", "FP_Equipment_Panel", (226, 226, 222), {"rough": 0.4}),
            ("BWO", "FP_BuildersWork_Proposed", (240, 170, 40), {"rough": 0.6, "alpha": 0.30})):
        M[key] = mk(name, p4.srgb(*c), **kw)
    M["MK"] = mk("FP_Clash_Marker", (1.0, 0.03, 0.02), rough=0.5, emit=2.5)
    return M


COLL = OrderedDict([("PUMP", "FP_00_PUMP_ROOM_L01"), ("RISER", "FP_01_RISERS"), ("RISER_SUP", "FP_02_RISER_SUPPORTS")])
LEVEL_SUB = OrderedDict([("MAIN", "MAINS"), ("BRANCH", "BRANCH_LINES"), ("HEAD", "SPRINKLERS"), ("SUP", "SUPPORTS")])
COLL_TAIL = OrderedDict([("BWO", "FP_93_BUILDERS_WORK_PROPOSED"), ("MK", "FP_94_CLASH_MARKERS"),
                         ("CAM", "FP_99_REVIEW_CAMERA")])


def build_collections(site):
    root = p4.coll_get(ROOT, bpy.context.scene.collection)
    C = {k: p4.coll_get(v, root) for k, v in COLL.items()}
    for lv in site.occ:
        lc = p4.coll_get(f"FP_{lv['code']}", root)
        for k, v in LEVEL_SUB.items():
            C[(lv["code"], k)] = p4.coll_get(f"FP_{lv['code']}_{v}", lc)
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
        el["name"] = f"FP_{p4.camel(el['typ'])}_{el['id']}"
        coll = C[(el["level"], el["coll"])] if el["coll"] in LEVEL_SUB else C[el["coll"]]
        el["collection"] = coll.name
        o = p4.anchor_of(el["bb"])
        gk = p4.geo_key(el["geo"], o)
        me = meshes.get(gk) or meshes.setdefault(gk, p4.make_mesh(el["name"], el["geo"], M, o))
        new_object(el["name"], me, coll, o, {
            "BIM_ID": el["id"], "BIM_Category": el["cat"], "BIM_Type": el["typ"], "BIM_System": el["sys"],
            "BIM_SystemName": p4.SYSTEMS[el["sys"]][0], "BIM_Level": el["level"], "BIM_Zone": el["side"],
            "BIM_Size": el["size"] or None, "BIM_DN": el["dn"], "BIM_Length_m": el["length"] or None,
            "CAD_Layer": p4.SYSTEMS[el["sys"]][3], "BIM_Phase": el["phase"],
            "BIM_Note": "Proposed - awaiting approval" if el["cat"].startswith("Builder") else None})
    return len(meshes)


def add_markers(pl, clash, C, M):
    by_id = {el["id"]: el for el in pl.els}
    ids = [r["element"] for r in clash["existing"]] + [r["a"] for r in clash["internal"]]
    for n, i in enumerate(ids, 1):
        bb = by_id[i]["bb"]
        g = Geo()
        g.box(bb[0] - 0.05, bb[3] + 0.05, bb[1] - 0.05, bb[4] + 0.05, bb[2] - 0.05, bb[5] + 0.05, "MK")
        ob = new_object(f"FP_ClashMarker_{n:04d}_{i}", p4.make_mesh(f"FP_ClashMarker_{n:04d}", g, M), C["MK"],
                        (0, 0, 0), {"BIM_Category": "Clash Marker"})
        ob.display_type = "WIRE"
    return len(ids)


def add_camera(C, site):
    lv = site.lv("L03")
    loc = Vector((1.6, 31.4, lv["F"] + 1.25))
    target = Vector((11.5, 13.0, lv["ceil"] - 0.2))
    cd = bpy.data.cameras.new(CAM_NAME)
    cd.lens, cd.clip_start, cd.clip_end = 16.0, 0.05, 400.0
    ob = new_object(CAM_NAME, cd, C["CAM"], loc, {"BIM_Category": "Review Camera",
                                                  "BIM_Note": "Stage 05 visual check: L03 SW wing ceiling"})
    ob.rotation_euler = (target - loc).to_track_quat("-Z", "Y").to_euler()
    return {"name": CAM_NAME, "location": [round(v, 3) for v in loc], "target": [round(v, 3) for v in target],
            "lens_mm": 16.0, "active_camera_changed": False}


# =============================================================================
# 7. QUANTITIES AND REPORT
# =============================================================================
def quantities(pl, clash, st, meta):
    els = pl.els
    pipe_len = defaultdict(float)
    fittings, valves, supports, equipment = Counter(), Counter(), Counter(), Counter()
    for el in els:
        t, c = el["typ"], el["cat"]
        if t in ("Pipe", "Sprinkler Branch Line"):
            pipe_len[f"{el['sys']} DN{el['dn']}"] += el["length"]
        if t == "Sprinkler Branch Line":
            fittings["Tee (branch line, incl. head outlets)"] += el["extra"]["tees"]
            fittings["End Cap (branch line)"] += el["extra"]["caps"]
        elif c == "Pipe Fitting":
            fittings[t] += 1
        elif c == "Pipe Accessory":
            valves[t] += 1
        elif c == "Pipe Support":
            supports[t] += 1
        elif "Equipment" in c:
            equipment[t] += 1
    heads = Counter(el["level"] for el in els if el["cat"] == "Sprinkler")
    bwo = [{"id": el["id"], "type": el["typ"], "level": el["level"], "box": [round(c, 3) for c in el["bb"]],
            **el["extra"]} for el in els if el["cat"].startswith("Builder")]
    planned, placed = sum(st["heads_planned"].values()), sum(st["heads_placed"].values())
    return OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "05 Fire Protection and Sprinklers"),
        ("disclaimer", DISCLAIMER), ("generated", meta["generated"]), ("input", meta["input"]),
        ("output", meta["output"]), ("objects_total", len(els)),
        ("linked_instances", {"objects": len(els), "unique_meshes": meta["unique_meshes"],
                              "vertices_total": sum(len(el["geo"].v) for el in els)}),
        ("count_by_category", dict(sorted(Counter(el["cat"] for el in els).items()))),
        ("count_by_system", dict(Counter(el["sys"] for el in els))),
        ("count_by_level", dict(sorted(Counter(el["level"] for el in els).items()))),
        ("sprinkler_heads_by_level", dict(sorted(heads.items()))),
        ("sprinkler_heads", {"grid_positions_planned": planned, "placed": placed, "omitted": planned - placed,
                             "omitted_reason": "obstacle on the branch route after shift up to 1.0 m (first hit "
                                               "object prefix counted)",
                             "omitted_first_hit_by_prefix": dict(st["omitted_by"].most_common())}),
        ("risers", {"wing_tip_DN150": 4, "core_DN150": 2}),
        ("pipe_length_m_by_system_dn", {k: round(v, 2) for k, v in sorted(pipe_len.items())}),
        ("pipe_length_note", "straight pipe incl. branch line assemblies; bends counted as fittings"),
        ("fittings", dict(sorted(fittings.items()))),
        ("valves_and_accessories", dict(sorted(valves.items()))),
        ("supports", dict(sorted(supports.items()))),
        ("supports_skipped_due_to_obstacles", st["hangers_skipped"]),
        ("equipment", dict(sorted(equipment.items()))),
        ("routing_decisions", st["decisions"]),
        ("builders_work_proposed", bwo),
        ("clash_check", OrderedDict([
            ("scope", "Stage 05 geometry only: mesh intersection against physical objects of Stages 01-04 and "
                      "between Stage 05 systems; clearances not checked"),
            ("stats", clash["stats"]), ("router_tests", st["router_tests"]),
            ("hard_clashes_existing", len(clash["existing"])), ("hard_clashes_internal", len(clash["internal"])),
            ("penetrations_in_proposed_openings", len(clash["bwo"])),
            ("existing", clash["existing"]), ("internal", clash["internal"]), ("penetrations", clash["bwo"])])),
        ("review_camera", meta["camera"]),
        ("reserved_zones_used", {"RSV-FP-RISER x4 (Stage 3)": "wing-tip sprinkler risers DN150",
                                 "RSV-FP-MAIN x4 (Stage 3)": "floor mains DN100 in the wing ceiling void",
                                 "Stage 4 FP reserve in PLB-W / PLB-E": "core sprinkler risers DN150",
                                 "Stage 1 high-level openings": "floor feeds (no new opening on floors)"}),
        ("open_items_carried", {"stage_03_3": {"hydraulic_trapeze_support_pairs_intersecting": 24,
                                               "structural_openings_awaiting_approval": 28,
                                               "anchor_details_awaiting_confirmation": 96},
                                "stage_04": {"proposed_openings_awaiting_approval": 18}}),
    ])


def report_text(Q):
    cc, sh = Q["clash_check"], Q["sprinkler_heads"]
    pl = Q["pipe_length_m_by_system_dn"]
    L = ["HORIZON BUSINESS CENTER - STAGE 05 - ПОЖЕЖОГАСІННЯ ТА СПРИНКЛЕРИ - КОРОТКИЙ ЗВІТ", "=" * 78,
         "Концептуальна візуалізаційна модель (ШІ). Не для будівництва, не сертифікована. Без гідравлічного розрахунку.",
         f"Вхід: {Q['input']['file']} (md5 {Q['input']['md5']}); вихід: {Q['output']}. Рендеринг не виконувався.",
         "", "1. ЩО СТВОРЕНО (фактичні кількості)",
         f"   Об'єктів Stage 05: {Q['objects_total']}; унікальних mesh: {Q['linked_instances']['unique_meshes']} "
         "(спринклери ділять одну геометрію).",
         f"   Спринклери: {sh['placed']} з {sh['grid_positions_planned']} позицій сітки 2.8 м; пропущено "
         f"{sh['omitted']} через перешкоди.",
         "   По поверхах: " + ", ".join(f"{k} {v}" for k, v in Q["sprinkler_heads_by_level"].items()) + ".",
         "   Стояки DN150: 4 на кінцях крил (RSV-FP-RISER) + 2 у шахтах ядра (резерв Stage 4).",
         "   Труби, м: " + ", ".join(f"{k} {v}" for k, v in pl.items()) + ".",
         "   Фітинги: " + ", ".join(f"{k} {v}" for k, v in Q["fittings"].items()) + ".",
         "   Арматура: " + ", ".join(f"{k} {v}" for k, v in Q["valves_and_accessories"].items()) + ".",
         "   Кріплення: " + ", ".join(f"{k} {v}" for k, v in Q["supports"].items())
         + f"; не встановлено через перешкоди: {Q['supports_skipped_due_to_obstacles']}.",
         "   Насосна L01 (західна ланка): " + ", ".join(f"{k} {v}" for k, v in Q["equipment"].items()) + ".",
         f"   Оглядова камера: {Q['review_camera']['name']} (L03, SW крило); активна камера сцени не змінена.",
         "", "2. ПЕРЕВІРКА НОВОЇ ГЕОМЕТРІЇ (один прогін)",
         f"   Жорсткі колізії з Stage 01-04: {cc['hard_clashes_existing']}; між системами Stage 05: "
         f"{cc['hard_clashes_internal']}.",
         f"   Проходи через запропоновані отвори: {cc['penetrations_in_proposed_openings']}. Зазори не перевірялись.",
         "", "3. ВІДКРИТІ ПИТАННЯ",
         f"   - {len(Q['builders_work_proposed'])} запропонованих отвори в плиті L01 (насосна) чекають погодження.",
         "   - Немає гідравлічного розрахунку; розміри труб і сітка спринклерів умовні.",
         "   - Кільцева мережа під землею та ввід води - 'by others' (заглушки біля основ стояків).",
         "   - Стелі не змодельовані; спринклери на умовній позначці стелі (низ балок - 0.40 м).",
         "   - Сходові клітки, шахти, ядро та торцеві смуги біля стояків без спринклерів.",
         "   - Приховане огородження: перевірка Stage 05 бере положення з координат об'єкта; перевірка Stage 04 "
         "могла не врахувати фасад.",
         f"   - Пропущено {sh['omitted']} спринклерів і {Q['supports_skipped_due_to_obstacles']} підвісів через "
         "перешкоди; див. JSON.",
         "   - Насосна в L01 - пропозиція; потрібне погодження архітектора.",
         "   Перенесено без змін: Stage 03.3 - 24 пари опор, 28 отворів, 96 анкерних вузлів; Stage 04 - 18 отворів.",
         "   Модель не готова до будівництва."]
    if cc["hard_clashes_existing"] or cc["hard_clashes_internal"]:
        L.insert(-2, "   - НЕВИРІШЕНІ КОЛІЗІЇ: див. JSON clash_check; маркери в FP_94_CLASH_MARKERS.")
    return "\n".join(L) + "\n"


# =============================================================================
# 8. ROLLBACK, MAIN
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
    orphans += [m for m in bpy.data.meshes if m.users == 0 and m.name.startswith("FP_") and m not in orphans]
    orphans += [m for m in bpy.data.materials if m.users == 0 and m.name.startswith("FP_")]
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
    if not bpy.data.collections.get("PLUMBING_SYSTEMS"):
        raise RuntimeError("Stage 04 collection PLUMBING_SYSTEMS not found - run on HORIZON_BC_STAGE_04.blend.")
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    meta = {"generated": time.strftime("%Y-%m-%d %H:%M:%S"),
            "input": {"file": os.path.basename(src), "md5": p4.file_md5(src) if src and os.path.isfile(src) else None},
            "output": os.path.basename(out)}
    if rollback():
        print("Stage 05: previous Stage 05 objects removed")
    site = Site()
    obs = Obstacles()
    pl = p4.Plan(site)
    st = {"heads_planned": Counter(), "heads_placed": Counter(), "omitted_by": Counter(), "hangers": 0,
          "hangers_skipped": 0, "decisions": []}
    build_pump_room(pl, site)
    for side in SIDES:
        build_side(pl, obs, site, side, st)
    for q in QUADS:
        build_quad(pl, obs, site, q, st)
    st["router_tests"] = obs.tests
    print(f"Stage 05: {len(pl.els)} elements, heads {sum(st['heads_placed'].values())}/"
          f"{sum(st['heads_planned'].values())}, router tests {obs.tests} ({time.time() - t0:.1f} s)")
    nf = Counter((d["item"], d["first_hit"]) for d in st["decisions"] if not d["clash_free"])
    for k, v in nf.items():
        print("  ROUTE-NOT-FREE", v, k)
    M = build_materials()
    C = build_collections(site)
    meta["unique_meshes"] = materialize(pl, C, M)
    lc = p4.find_lc(bpy.context.view_layer.layer_collection, COLL_TAIL["BWO"])
    if lc:
        lc.exclude = True
    meta["camera"] = add_camera(C, site)
    clash = p4.clash_check(pl)
    n_mk = add_markers(pl, clash, C, M)
    print(f"Stage 05 clash check: existing {len(clash['existing'])}, internal {len(clash['internal'])}, "
          f"in proposed openings {len(clash['bwo'])}, markers {n_mk} ({clash['stats']['seconds']} s)")
    for r in clash["existing"][:40]:
        print("  CLASH", r["element"], r["type"], "x", r["obstacle"])
    for r in clash["internal"][:40]:
        print("  INTERNAL", r["a"], r["a_type"], "x", r["b"], r["b_type"])
    Q = quantities(pl, clash, st, meta)
    E = {"project": "HORIZON BUSINESS CENTER", "stage": "05", "disclaimer": DISCLAIMER,
         "elements": [{"id": el["id"], "name": el["name"], "category": el["cat"], "type": el["typ"],
                       "system": el["sys"], "level": el["level"], "zone": el["side"], "size": el["size"],
                       "dn": el["dn"], "length_m": el["length"], "collection": el["collection"],
                       "bbox": [round(c, 3) for c in el["bb"]]} for el in pl.els]}
    rep = report_text(Q)
    qs, es = json.dumps(Q, indent=1, ensure_ascii=False), json.dumps(E, separators=(",", ":"), ensure_ascii=False)
    os.makedirs(rep_dir, exist_ok=True)
    for name, body in ((TXT_Q, qs), (TXT_E, es), (TXT_R, rep)):
        p4.write_text_block(name, body)
        with open(os.path.join(rep_dir, name), "w", encoding="utf-8", newline="\n") as fh:
            fh.write(body)
    sc = bpy.context.scene
    sc["HBC_Stage5_prev_stage"] = sc.get("HBC_Stage", 4)
    sc["HBC_Stage"] = STAGE
    if a["save"] and bpy.app.background:
        bpy.ops.wm.save_as_mainfile(filepath=out, compress=True)
        print(f"Stage 05: saved {out}")
    print(f"Stage 05: reports in {rep_dir}; total {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()
