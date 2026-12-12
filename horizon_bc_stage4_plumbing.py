"""
HORIZON BUSINESS CENTER - STAGE 04 - PLUMBING AND DRAINAGE (visualization model)
================================================================================
AI-assisted conceptual BIM/MEP visualization for a 40-second presentation.
NOT construction documentation and NOT a hydraulic design: pipe sizes are
nominal sizes chosen for a believable look, not calculated.

Continues the accepted Stage 03.3 model (HORIZON_BC_STAGE_03_3.blend). Nothing of
Stages 01-03.3 is edited: every new object carries HBC_Stage = 4, lives under the
PLUMBING_SYSTEMS collection tree and uses PLB_* materials. Proposed builder's work
is only recorded (transparent boxes in an excluded collection), never cut.

Run (Blender 5.3.1, background, no render):
    blender -b HORIZON_BC_STAGE_03_3.blend -P horizon_bc_stage4_plumbing.py --
            --out <dir>/HORIZON_BC_STAGE_04.blend [--reports <dir>] [--no-save]
Re-running on a Stage 04 file removes the previous Stage 04 objects first.

Layout (coordinates in metres, Stage 1 grid; west side written, east side mirrored x' = 58.8 - x)
* Core toilet blocks on L01-L06 beside the central core, at the reserved PLB-W / PLB-E
  plumbing shafts: west = gents (4 WC, 3 urinals, 3 basins, cleaner's sink), east =
  ladies (4 WC, accessible WC + basin, 3 basins, cleaner's sink). Fixtures on both
  faces of a 0.40 m service chase (IPS panels), wall-hung WCs on concealed frames.
* Risers in PLB-W / PLB-E: incoming main (MCW, up-feed to the roof tank), boosted cold
  water (DCW, down-feed), hot water flow (DHW) and circulation return (DHWR), soil
  stack DN100 with an air admittance valve at the head. Fire-protection space in the
  same shafts is kept free (reserved zone for Stage 05).
* Water branches leave the shafts through the existing Stage 1 high-level PLB
  openings; soil branches run in the chase and need a proposed low-level opening.
* Roof plant beside the core (west and east): cold water storage tank, twin booster
  set, electric DHW storage calorifier with circulation pump.
* Rainwater: one roof outlet per wing tip, stacks in the Stage 3 reserved zones
  RSV-PLB-RISER of the four wing-tip MEP risers.
"""

import contextlib
import hashlib
import json
import math
import os
import re
import sys
import time
from collections import Counter, OrderedDict, defaultdict

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

# =============================================================================
# 0. CONFIGURATION
# =============================================================================
STAGE = 4
ROOT = "PLUMBING_SYSTEMS"
DEFAULT_OUT = "HORIZON_BC_STAGE_04.blend"
REPORT_DIR = "HBC_Stage4_Reports"
TXT_Q, TXT_E, TXT_R = "HBC_Plumbing_Quantities.json", "HBC_Plumbing_Elements.json", "HBC_Stage4_Report_UA.txt"
PREV_ROOTS = {"HORIZON_BUSINESS_CENTER": "S1", "HVAC_SYSTEMS": "HVAC", "HYDRONIC_SYSTEMS": "HYD"}
NON_PHYSICAL = ("SUPERSEDED", "ISSUES", "MARKERS", "BUILDERS_WORK", "RESERVED", "_OPEN_", "RESOLVED", "VIEWS",
                "SITE_GRIDS", "CAMERAS")
DISCLAIMER = ("AI-assisted conceptual visualization model - NOT for construction. Pipe sizes are nominal "
              "(not calculated); fixture layout, plant and openings are proposals.")
MX, MY = 58.8, 67.2
SEG_BIG, SEG_SMALL = 16, 12
PIPE_STEP = 0.25                  # long cylinders are split into rings (local clash classification)
BWO_TOL = 0.30                    # an intersection counts as builder's work if it lies in a BWO box (+tol)

SYSTEMS = OrderedDict([
    # code: (name, sRGB colour, insulation mm, CAD layer)
    ("MCW", ("Mains Cold Water (incoming)", (0, 104, 124), 13, "P-DW-MAIN")),
    ("DCW", ("Domestic Cold Water (boosted)", (0, 170, 190), 13, "P-DW-COLD")),
    ("DHW", ("Domestic Hot Water Flow", (204, 32, 120), 20, "P-DW-HOT-FLOW")),
    ("DHWR", ("Domestic Hot Water Circulation Return", (242, 134, 192), 20, "P-DW-HOT-RETN")),
    ("SAN", ("Soil and Waste Drainage", (124, 82, 46), 0, "P-SAN-SOIL")),
    ("RW", ("Rainwater Drainage", (48, 126, 58), 0, "P-SAN-RAIN")),
    ("FIX", ("Sanitary Fixtures", None, 0, "P-FIXT")),
    ("EQ", ("Plumbing Equipment", None, 0, "P-EQPM")),
    ("SUP", ("Plumbing Supports", None, 0, "P-HNGR")),
    ("IPS", ("Duct Panels (IPS, visual context)", None, 0, "A-IPS")),
    ("RSV", ("Reserved Zone (future Stage 05)", None, 0, "M-RSV-ZONE")),
    ("BWO", ("Proposed Builder's Work", None, 0, "S-BWO-PROP")),
])
DRAIN = ("SAN", "RW")
WATER_OD = {15: 15.0, 20: 22.0, 25: 28.0, 32: 35.0, 40: 42.0, 50: 54.0}     # stainless press-fit, mm
DRAIN_OD = {40: 40.0, 50: 50.0, 100: 110.0}                                 # PP-HT / HDPE, mm

# --- central core plumbing (local west coordinates) --------------------------
X_R = {"MCW": 25.62, "DCW": 25.82, "DHW": 26.03, "DHWR": 26.22}             # water risers, x
Y_R = 37.98                                                                 # water risers, y
DN_R = {"MCW": 50, "DCW": 50, "DHW": 40, "DHWR": 20}
DN_F = {"DCW": 32, "DHW": 25, "DHWR": 15}                                   # floor branches
YK_F = {"DCW": 38.10, "DHW": 38.26, "DHWR": 38.42}                          # floor branch lanes (y)
YK_RF = {"MCW": 38.10, "DCW": 38.26, "DHW": 38.42, "DHWR": 38.58}           # roof lanes (y)
X_DROP = {"DCW": 24.60, "DHW": 24.78, "DHWR": 24.92}                        # drops beside the core wall
Y_HDR = {"DCW": 38.56, "DHW": 38.68, "DHWR": 38.80}                         # chase headers (y)
Z_HDR = 1.25                                                                # chase headers above FFL
X_SAN, Y_SAN = 25.60, 38.70                                                 # soil stack
Y_DRN = 38.70                                                               # chase soil branch (y)
DRN_X0, DRN_X1, DRN_Z0, DRN_Z1 = 19.85, 25.53, 0.24, 0.16                   # soil branch, falls to the stack
Z_LOW = -0.90                                                               # base stubs (shaft floor = raft -1.20)
Z_RF = 24.90                                                                # roof pipework axis
X_JOINT = 25.20                                                             # indoor / outdoor insulation joint
Z_STACK_TOP = 24.30
CHASE_X0, CHASE_X1, BOX_X1 = 19.70, 24.45, 25.048
Y_S, Y_N = 38.48, 38.92                                                     # outer faces of the chase panels
CHASE_H = 1.35
DCW_END = 19.95
X_E_DHW = {"W": 22.30, "E": 21.20}                                          # end of the DHW loop

BLOCK_FIX = {   # kind, x  (north face: WC, SINK; south face: URINAL, BASIN, WC_ACC, BASIN_ACC)
    "W": [("WC", 20.25), ("WC", 21.15), ("WC", 22.05), ("WC", 22.95), ("SINK", 24.15),
          ("URINAL", 20.10), ("URINAL", 20.75), ("URINAL", 21.40),
          ("BASIN", 22.45), ("BASIN", 23.15), ("BASIN", 23.85)],
    "E": [("WC", 20.25), ("WC", 21.15), ("WC", 22.05), ("WC", 22.95), ("SINK", 24.15),
          ("WC_ACC", 20.45), ("BASIN_ACC", 21.35),
          ("BASIN", 22.45), ("BASIN", 23.15), ("BASIN", 23.85)],
}
FIX_TYPE = {"WC": "WC Wall-Hung", "WC_ACC": "WC Wall-Hung Accessible", "URINAL": "Urinal",
            "BASIN": "Wash Basin (Vanity)", "BASIN_ACC": "Wash Basin (Accessible)", "SINK": "Cleaner's Sink"}

# roof plant routes after the core wall (local west), see build_core_side()
ROOF_PATH = {
    "MCW": [(24.75, 38.10, Z_RF), (24.75, 35.55, Z_RF), (24.75, 35.55, 25.40), (24.29, 35.55, 25.40)],
    "DCW": [(24.55, 38.26, Z_RF), (24.55, 37.65, Z_RF), (24.55, 37.65, 24.40), (22.80, 37.65, 24.40)],
    "DHW": [(24.25, 38.42, Z_RF), (24.25, 40.05, Z_RF), (24.25, 40.05, 25.70), (23.87, 40.05, 25.70)],
    "DHWR": [(24.45, 38.58, Z_RF), (24.45, 40.35, Z_RF), (23.87, 40.35, Z_RF)],
}
PUMP_X = (22.95, 23.55)

# --- rainwater (local SW wing tip; Stage 3 reserve RSV-PLB-RISER 12.82-13.24 x 2.26-2.78) ---
RW_X, RW_Y, RW_OUT = 13.03, 2.52, (12.78, 3.60)
RW_Z_RUN = 23.45                                                            # under the roof slab (23.75)


# =============================================================================
# 1. SIZES
# =============================================================================
def od(s, dn):
    return (DRAIN_OD if s in DRAIN else WATER_OD)[dn] / 1000.0


def r_out(s, dn, outdoor=False):
    ins = SYSTEMS[s][2]
    if ins and outdoor:
        ins += 10
    return od(s, dn) / 2 + ins / 1000.0


def bend_r(s, dn, outdoor=False):
    if s in DRAIN:
        return r_out(s, dn) + 0.02
    return max(1.0 * od(s, dn), r_out(s, dn, outdoor) + 0.004)


def size_txt(s, dn, outdoor=False):
    if s in DRAIN:
        return f"DN{dn} (OD {od(s, dn) * 1000:g})"
    ins = SYSTEMS[s][2] + (10 if outdoor else 0)
    return f"DN{dn} ({od(s, dn) * 1000:g} mm) + {ins} mm insulation"


def stub_end(s, dn, p, d, outdoor=False):
    return Vector(p) + Vector(d) * (r_out(s, dn, outdoor) + 0.015)


def srgb(r, g, b):
    def f(c):
        c /= 255.0
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
    return (f(r), f(g), f(b))


# =============================================================================
# 2. GEOMETRY KERNEL (after the Stage 3 kernel; materials are keys)
# =============================================================================
BOX_FACES = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))


def perp(u):
    a = Vector((0, 0, 1)) if abs(u.z) < 0.9 else Vector((1, 0, 0))
    p = u.cross(a).normalized()
    return p, u.cross(p).normalized()


class Geo:
    __slots__ = ("v", "f", "m", "s")

    def __init__(self):
        self.v, self.f, self.m, self.s = [], [], [], []

    def add(self, verts, faces, mat, ns=0):
        o = len(self.v)
        self.v.extend(verts)
        for j, fc in enumerate(faces):
            self.f.append(tuple(o + i for i in fc))
            self.m.append(mat)
            self.s.append(j < ns)

    def box(self, x0, x1, y0, y1, z0, z1, mat):
        x0, x1 = min(x0, x1), max(x0, x1)
        y0, y1 = min(y0, y1), max(y0, y1)
        z0, z1 = min(z0, z1), max(z0, z1)
        self.add([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                  (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], BOX_FACES, mat)

    def obox(self, c, ax, ay, hx, hy, hz, mat):
        c, ax, ay = Vector(c), Vector(ax), Vector(ay)
        az = ax.cross(ay)
        vs = []
        for sz in (-1, 1):
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                vs.append(tuple(c + ax * (sx * hx) + ay * (sy * hy) + az * (sz * hz)))
        self.add(vs, BOX_FACES, mat)

    def cyl(self, a, b, r, mat, seg=None, cap=True, step=None):
        a, b = Vector(a), Vector(b)
        d = b - a
        length = d.length
        if length < 1e-6:
            return
        u = d / length
        seg = seg or (SEG_BIG if r > 0.05 else SEG_SMALL)
        p, q = perp(u)
        ring = [p * math.cos(2 * math.pi * k / seg) + q * math.sin(2 * math.pi * k / seg) for k in range(seg)]
        nr = math.ceil(length / step - 1e-9) if step and length > step else 1
        vs = []
        for j in range(nr + 1):
            c = a + d * (j / nr)
            vs.extend(tuple(c + w * r) for w in ring)
        fs = []
        for j in range(nr):
            o0, o1 = j * seg, (j + 1) * seg
            fs.extend((o0 + k, o0 + (k + 1) % seg, o1 + (k + 1) % seg, o1 + k) for k in range(seg))
        ns = len(fs)
        if cap:
            fs.append(tuple(range(seg - 1, -1, -1)))
            fs.append(tuple(range(nr * seg, (nr + 1) * seg)))
        self.add(vs, fs, mat, ns)

    def cone(self, a, b, r0, r1, mat, seg=None):
        a, b = Vector(a), Vector(b)
        d = b - a
        if d.length < 1e-6:
            return
        u = d.normalized()
        seg = seg or (SEG_BIG if max(r0, r1) > 0.05 else SEG_SMALL)
        p, q = perp(u)
        ring = [p * math.cos(2 * math.pi * k / seg) + q * math.sin(2 * math.pi * k / seg) for k in range(seg)]
        vs = [tuple(a + w * r0) for w in ring] + [tuple(b + w * r1) for w in ring]
        fs = [(k, (k + 1) % seg, seg + (k + 1) % seg, seg + k) for k in range(seg)]
        fs.append(tuple(range(seg - 1, -1, -1)))
        fs.append(tuple(range(seg, 2 * seg)))
        self.add(vs, fs, mat, seg)

    def bend(self, corner, d0, d1, big_r, r, mat, seg=None):
        """Circular bend of any angle between unit directions d0 (in) and d1 (out)."""
        ang = d0.angle(d1)
        t = big_r * math.tan(ang / 2)
        start = corner - d0 * t
        n = (d1 - d0 * d0.dot(d1)).normalized()
        c = start + n * big_r
        b = d0.cross(n)
        nb = max(3, round(ang / (math.pi / 2) * 6))
        seg = seg or (SEG_BIG if r > 0.05 else SEG_SMALL)
        vs = []
        for j in range(nb + 1):
            phi = ang * j / nb
            rad = -n * math.cos(phi) + d0 * math.sin(phi)
            pc = c + rad * big_r
            vs.extend(tuple(pc + (b * math.cos(2 * math.pi * k / seg) + rad * math.sin(2 * math.pi * k / seg)) * r)
                      for k in range(seg))
        fs = []
        for j in range(nb):
            o0, o1 = j * seg, (j + 1) * seg
            fs.extend((o0 + k, o0 + (k + 1) % seg, o1 + (k + 1) % seg, o1 + k) for k in range(seg))
        self.add(vs, fs, mat, len(fs))

    def ring(self, c, u, r, w, mat):
        c, u = Vector(c), Vector(u).normalized()
        self.cyl(c - u * (w / 2), c + u * (w / 2), r, mat)

    def bbox(self):
        xs, ys, zs = zip(*self.v, strict=True)
        return [min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)]

    def mirrored(self, mx, my):
        g = Geo()
        g.v = [((MX - x) if mx else x, (MY - y) if my else y, z) for x, y, z in self.v]
        g.f = [tuple(reversed(f)) for f in self.f] if mx != my else list(self.f)
        g.m, g.s = list(self.m), list(self.s)
        return g


def xf(p, mir):
    x, y, z = p
    return ((MX - x) if mir[0] else x, (MY - y) if mir[1] else y, z)


def aabb_hit(a, b, m=0.0):
    return all(a[k] - m <= b[k + 3] and b[k] - m <= a[k + 3] for k in range(3))


def inside(p, bb, tol=0.0):
    return all(bb[k] - tol <= p[k] <= bb[k + 3] + tol for k in range(3))


class GridHash:
    def __init__(self, cell=2.0):
        self.cell, self.cells = cell, defaultdict(list)

    def _rng(self, bb):
        c = self.cell
        return [range(math.floor(bb[k] / c), math.floor(bb[k + 3] / c) + 1) for k in range(3)]

    def insert(self, idx, bb):
        rx, ry, rz = self._rng(bb)
        for i in rx:
            for j in ry:
                for k in rz:
                    self.cells[(i, j, k)].append(idx)

    def query(self, bb):
        rx, ry, rz = self._rng(bb)
        found = set()
        for i in rx:
            for j in ry:
                for k in rz:
                    found.update(self.cells.get((i, j, k), ()))
        return found


# =============================================================================
# 3. SITE DATA (Stage 1 design data text block) + layout sanity checks
# =============================================================================
class Site:
    def __init__(self):
        dd = json.loads(bpy.data.texts["HBC_DesignData.json"].as_string())
        self.levels = dd["levels"]
        self.occ = [lv for lv in self.levels if lv["occupied"]]
        self.next_z = {lv["code"]: self.levels[i + 1]["elevation"]
                       for i, lv in enumerate(self.levels) if lv["occupied"]}
        self.roof = dd["roof"]["elevation"]
        sh = {s["id"]: s for s in dd["shafts"]}
        checks = [
            (len(self.occ) == 6, "six occupied levels"),
            (sh["PLB-W"]["bbox_xy"] == [25.35, 29.3, 37.8, 39.2], "PLB-W shaft position"),
            (sh["PLB-E"]["bbox_xy"] == [29.5, 33.45, 37.8, 39.2], "PLB-E shaft position"),
            (sh["MS-SW"]["bbox_xy"] == [12.8, 14.4, 0.8, 2.8], "MS-SW riser position"),
            (dd["core"]["outer_bbox_xy"][0] == 25.05, "core west face"),
            (abs(self.roof - 24.0) < 1e-6, "roof level"),
            (dd["structure"]["raft_top"] == -1.2, "raft top"),
        ]
        bad = [t for ok, t in checks if not ok]
        if bad:
            raise RuntimeError("Stage 1 design data differs from the layout this script assumes: " + ", ".join(bad))

    def level_of(self, z):
        code = self.levels[0]["code"]
        for lv in self.levels:
            if z >= lv["elevation"] - 1e-6:
                code = lv["code"]
        return code

    def zw(self, code):
        """Floor water branch axis: inside the existing PLB opening [next - 1.05, next - 0.35]."""
        return self.next_z[code] - 0.80


# =============================================================================
# 4. ELEMENT REGISTRY
# =============================================================================
class Plan:
    def __init__(self, site):
        self.site = site
        self.els = []

    def add(self, typ, cat, sys_, geo, side, mir, coll, size="", dn=None, length=0.0, links=(), phase="",
            extra=None, path=None, level=None):
        if not geo.v:
            return None
        g = geo.mirrored(*mir) if any(mir) else geo
        bb = g.bbox()
        el = {"typ": typ, "cat": cat, "sys": sys_, "geo": g, "side": side, "coll": coll, "size": size, "dn": dn,
              "length": round(length, 4), "links": set(links), "phase": phase, "extra": extra or {}, "bb": bb,
              "level": level or self.site.level_of(0.5 * (bb[2] + bb[5])),
              "path": [[round(c, 4) for c in xf(p, mir)] for p in path] if path else None}
        self.els.append(el)
        return el


# =============================================================================
# 5. FITTINGS, VALVES, ACCESSORIES
# =============================================================================
VALVE_LEN = {"Isolation Valve (Ball)": (0.05, 2.0), "Check Valve": (0.06, 1.8),
             "Circulation Balancing Valve": (0.06, 2.4), "Thermostatic Circulation Valve": (0.06, 2.2)}
VALVE_BODY = {"Isolation Valve (Ball)": 1.3, "Check Valve": 1.5, "Circulation Balancing Valve": 1.45,
              "Thermostatic Circulation Valve": 1.45}


def valve_len(typ, s, dn):
    a, k = VALVE_LEN[typ]
    return a + k * od(s, dn)


def handle_dir(u):
    return Vector((0, 0, 1)) if abs(u.z) < 0.9 else Vector((1, 0, 0))


def draw_valve(geo, typ, c, u, s, dn, w=None):
    rs = od(s, dn) / 2
    half = valve_len(typ, s, dn) / 2
    a, b = c - u * half, c + u * half
    w = Vector(w) if w is not None else handle_dir(u)
    v = u.cross(w).normalized()
    rb = VALVE_BODY[typ] * rs + 0.006
    body = "V:" + s
    geo.cyl(a, b, rb, body)
    geo.cyl(a, a + u * 0.012, rb * 1.12 + 0.002, "STEEL", seg=6)
    geo.cyl(b - u * 0.012, b, rb * 1.12 + 0.002, "STEEL", seg=6)
    h0 = c + w * rb
    if typ == "Isolation Valve (Ball)":
        geo.cyl(h0, h0 + w * 0.016, 0.005, "HANDLE")
        lev = 0.06 + 1.5 * od(s, dn)
        geo.obox(h0 + w * 0.02 + u * (lev * 0.35), u, v, lev / 2, 0.008, 0.004, "HANDLE")
    elif typ in ("Circulation Balancing Valve", "Thermostatic Circulation Valve"):
        t = c + w * (rb + 0.03)
        geo.cyl(c, t, rs * 0.6 + 0.005, body)
        geo.cyl(t, t + w * 0.012, rs * 0.9 + 0.014, "HANDLE")
    elif typ == "Check Valve":
        geo.obox(c + w * (rb + 0.004), u, v, half * 0.5, 0.006, 0.004, "STEEL")


def item_half(it, s, dn, outdoor):
    kind = it[0]
    if kind == "tee":
        return r_out(it[3], it[4], outdoor) + 0.02
    if kind == "valve":
        return valve_len(it[2], s, dn) / 2
    if kind == "access":
        return 0.09
    return 0.08  # pump


def route(pl, pts, s, dn, net, coll, mir, side, items=(), outdoor=False, radius=None, stands=False,
          stand_ok=None, phase=""):
    """Polyline run: pipes, bends at corners, inline tees / valves / access fittings / pumps.
    radius: None | float | {corner index: radius}. Returns the number of items placed."""
    P = []
    for p in pts:
        p = Vector(p)
        if not P or (p - P[-1]).length > 1e-6:
            P.append(p)
    n = len(P)
    ro = r_out(s, dn, outdoor)
    rb0 = bend_r(s, dn, outdoor)
    mat = ("P:" if s in DRAIN else "I:") + s
    size = size_txt(s, dn, outdoor)
    dirs = [(P[i + 1] - P[i]).normalized() for i in range(n - 1)]
    lens = [(P[i + 1] - P[i]).length for i in range(n - 1)]
    trim = [0.0] * n
    for i in range(1, n - 1):
        ang = dirs[i - 1].angle(dirs[i])
        if ang < 0.03:
            continue
        rr = radius.get(i, rb0) if isinstance(radius, dict) else (radius or rb0)
        trim[i] = rr * math.tan(ang / 2)
        g = Geo()
        g.bend(P[i], dirs[i - 1], dirs[i], rr, ro, mat)
        pl.add("Bend" if s in DRAIN else "Elbow", "Pipe Fitting", s, g, side, mir, coll, size, dn,
               length=rr * ang, links=(net,), phase=phase, extra={"angle_deg": round(math.degrees(ang), 1)})
    placed = 0
    for i in range(n - 1):
        d = dirs[i]
        a = P[i] + d * trim[i]
        seg_len = lens[i] - trim[i] - trim[i + 1]
        if seg_len < -1e-4:
            print(f"WARNING {net}: bends overlap on segment {i} ({seg_len:.3f} m)")
        found = []
        for it in items:
            p = Vector(it[1])
            t0 = (p - P[i]).dot(d)
            if -1e-6 <= t0 <= lens[i] + 1e-6 and (P[i] + d * t0 - p).length < 2e-3:
                found.append((t0 - trim[i], it))
        found.sort(key=lambda e: e[0])
        cur = 0.0
        for t, it in found:
            hl = item_half(it, s, dn, outdoor)
            if t - hl < cur - 1e-4 or t + hl > seg_len + 1e-4:
                print(f"WARNING {net}: item {it[0]} at {tuple(round(c, 3) for c in it[1])} overlaps a neighbour")
            _pipe(pl, a + d * cur, a + d * (t - hl), s, dn, ro, mat, size, net, coll, mir, side, phase,
                  stands, stand_ok)
            _item(pl, it, a + d * t, d, s, dn, ro, net, coll, mir, side, outdoor, phase)
            placed += 1
            cur = t + hl
        _pipe(pl, a + d * cur, a + d * seg_len, s, dn, ro, mat, size, net, coll, mir, side, phase, stands, stand_ok)
    if placed != len(items):
        print(f"WARNING {net}: {len(items) - placed} inline item(s) not on the route")
    return placed


def _pipe(pl, a, b, s, dn, ro, mat, size, net, coll, mir, side, phase, stands, stand_ok):
    length = (b - a).length
    if length < 0.003:
        return
    g = Geo()
    g.cyl(a, b, ro, mat, step=PIPE_STEP)
    pl.add("Pipe", "Pipe", s, g, side, mir, coll, size, dn, length=length, links=(net,), phase=phase, path=[a, b])
    u = (b - a) / length
    if stands and abs(u.z) < 0.01 and length > 0.35:
        k = max(1, math.ceil((length - 0.24) / 1.5 - 1e-9))
        for j in range(k):
            p = a + u * (0.12 + (length - 0.24) * (j + 0.5) / k)
            if stand_ok is None or stand_ok(p):
                roof_stand(pl, p, u, ro, net, mir, side)


def _item(pl, it, c, d, s, dn, ro, net, coll, mir, side, outdoor, phase):
    kind = it[0]
    g = Geo()
    if kind == "tee":
        bdir, bs, bdn, bnet = Vector(it[2]).normalized(), it[3], it[4], it[5]
        hl = item_half(it, s, dn, outdoor)
        mat = ("P:" if s in DRAIN else "I:") + s
        g.cyl(c - d * hl, c + d * hl, ro * 1.06 + 0.002, mat)
        g.cyl(c, c + bdir * (ro + 0.015), r_out(bs, bdn, outdoor) * 1.06 + 0.002, mat)
        typ = "Branch Tee (Swept)" if s in DRAIN else "Tee"
        pl.add(typ, "Pipe Fitting", s, g, side, mir, coll, f"{size_txt(s, dn, outdoor)} x DN{bdn}", dn,
               links=(net, bnet), phase=phase)
    elif kind == "valve":
        typ = it[2]
        draw_valve(g, typ, c, d, s, dn, it[3] if len(it) > 3 else None)
        pl.add(typ, "Pipe Accessory", s, g, side, mir, coll, f"DN{dn}", dn, links=(net,), phase=phase)
    elif kind == "access":
        sd = Vector(it[2]).normalized()
        g.cyl(c - d * 0.09, c + d * 0.09, ro * 1.08 + 0.003, "P:" + s)
        g.obox(c + sd * (ro * 1.08 + 0.012), d, sd, 0.06, 0.012, 0.045, "STEEL")
        pl.add("Access Pipe (Rodding Eye)", "Pipe Fitting", s, g, side, mir, coll, f"DN{dn}", dn, links=(net,),
               phase=phase)
    else:  # inline circulation pump
        w = handle_dir(d)
        g.cyl(c - d * 0.08, c + d * 0.08, od(s, dn) * 0.8 + 0.012, "V:" + s)
        g.obox(c + w * 0.06, d, d.cross(w).normalized(), 0.045, 0.045, 0.035, "EQ_MOTOR")
        pl.add("Circulation Pump (Inline)", "Mechanical Equipment", s, g, side, mir, coll, f"DN{dn}", dn,
               links=(net,), phase=phase)


def end_piece(pl, p, d, s, dn, net, coll, mir, side, typ, phase, outdoor=False):
    p, d = Vector(p), Vector(d).normalized()
    ro = r_out(s, dn, outdoor)
    g = Geo()
    g.cyl(p - d * 0.004, p + d * 0.014, ro * 1.04 + 0.002, "V:" + s if s not in DRAIN else "P:" + s)
    if "Drain Valve" in typ:
        g.cyl(p + d * 0.014, p + d * 0.07, od(s, dn) * 0.45 + 0.004, "V:" + s)
        g.cyl(p + d * 0.05, p + d * 0.05 + Vector((1, 0, 0)) * 0.05, 0.007, "HANDLE")
    pl.add(typ, "Pipe Fitting" if "Valve" not in typ else "Pipe Accessory", s, g, side, mir, coll, f"DN{dn}", dn,
           links=(net,), phase=phase)


# =============================================================================
# 6. SUPPORTS
# =============================================================================
def roof_stand(pl, p, u, ro, net, mir, side):
    z0 = 24.003
    top = p.z - ro - 0.002
    q = Vector((-u.y, u.x, 0.0))
    g = Geo()
    g.box(p.x - 0.06, p.x + 0.06, p.y - 0.06, p.y + 0.06, z0, z0 + 0.012, "SUP")
    g.box(p.x - 0.02, p.x + 0.02, p.y - 0.02, p.y + 0.02, z0 + 0.012, top - 0.03, "SUP")
    g.obox(Vector((p.x, p.y, top - 0.015)), q, u, 0.09, 0.02, 0.015, "SUP")
    g.ring(p, u, ro + 0.004, 0.03, "SUP_DARK")
    pl.add("Roof Pipe Stand", "Pipe Support", "SUP", g, side, mir, "ROOF_SUP", links=(net,), phase="ROOF_PLANT")


def riser_bracket(pl, side, mir, z, pipes, x_wall, y_ch, code, coll="RISER_SUP"):
    """Channel fixed to the wall at x_wall running east, clamps around (x, y, r, net) pipes."""
    g = Geo()
    inline = len(pipes) == 1 and abs(pipes[0][1] - y_ch) < 1e-6        # single pipe on the channel line
    x_end = pipes[0][0] - pipes[0][2] - 0.005 if inline else max(p[0] for p in pipes) + 0.07
    g.box(x_wall + 0.002, x_end, y_ch - 0.02, y_ch + 0.02, z - 0.02, z + 0.02, "SUP")
    for x, y, r, _ in pipes:
        g.ring((x, y, z), (0, 0, 1), r + 0.005, 0.03, "SUP_DARK")
        if not inline:
            y0, y1 = sorted((y_ch + (0.02 if y > y_ch else -0.02), y + (-(r + 0.005) if y > y_ch else r + 0.005)))
            g.box(x - 0.008, x + 0.008, y0, y1, z - 0.012, z + 0.012, "SUP_DARK")
    pl.add("Riser Bracket (41x41 Channel + Clamps)", "Pipe Support", "SUP", g, side, mir, coll,
           links=[p[3] for p in pipes], phase="RISERS", level=code)


def greedy_positions(lo, hi, forbid, step_max, step_min=0.5):
    def ok(x):
        return all(not (a <= x <= b) for a, b in forbid)
    cand = [round(lo + 0.01 * k, 3) for k in range(int((hi - lo) / 0.01) + 1)]
    cand = [x for x in cand if ok(x)]
    if not cand:
        return []
    out = [cand[0]]
    while True:
        nxt = [x for x in cand if out[-1] + step_min <= x <= out[-1] + step_max]
        if nxt:
            out.append(nxt[-1])
        else:
            later = [x for x in cand if x > out[-1] + step_max]
            if not later:
                break
            out.append(later[0])
        if out[-1] >= cand[-1] - 1e-9:
            break
    return out


# =============================================================================
# 7. FIXTURES AND EQUIPMENT (local coordinates; yf = panel face, sg = outward sign)
# =============================================================================
def fx_wc(g, x, yf, sg, z0, accessible=False):
    def Y(d):
        return yf + sg * d
    g.box(x - 0.18, x + 0.18, Y(0.003), Y(0.20), z0 + 0.14, z0 + 0.40, "CERAMIC")
    cy = Y(0.36)
    g.cone((x, cy, z0 + 0.19), (x, cy, z0 + 0.39), 0.13, 0.185, "CERAMIC")
    g.cyl((x, cy, z0 + 0.39), (x, cy, z0 + 0.405), 0.192, "SEAT")
    g.cyl((x, Y(0.355), z0 + 0.405), (x, Y(0.355), z0 + 0.428), 0.185, "SEAT")
    g.box(x - 0.12, x + 0.12, Y(0.003), Y(0.014), z0 + 0.98, z0 + 1.14, "CHROME")
    g.box(x - 0.19, x + 0.19, Y(-0.14), Y(-0.02), z0 + 0.60, z0 + 1.10, "CISTERN")
    for dx in (-0.22, 0.22):
        g.box(x + dx - 0.02, x + dx + 0.02, Y(-0.08), Y(-0.04), z0 + 0.005, z0 + 1.12, "FRAME")
    g.box(x - 0.24, x + 0.24, Y(-0.08), Y(-0.04), z0 + 0.50, z0 + 0.54, "FRAME")
    if accessible:
        for dx in (-0.40, 0.40):
            g.box(x + dx - 0.04, x + dx + 0.04, Y(0.003), Y(0.02), z0 + 0.70, z0 + 0.86, "CHROME")
            g.cyl((x + dx, Y(0.02), z0 + 0.78), (x + dx, Y(0.75), z0 + 0.78), 0.016, "CHROME")


def fx_urinal(g, x, yf, sg, z0):
    def Y(d):
        return yf + sg * d
    g.box(x - 0.17, x + 0.17, Y(0.003), Y(0.17), z0 + 0.42, z0 + 1.02, "CERAMIC")
    g.cyl((x, Y(0.17), z0 + 0.42), (x, Y(0.17), z0 + 1.02), 0.17, "CERAMIC")
    g.cyl((x, Y(0.20), z0 + 0.60), (x, Y(0.20), z0 + 0.95), 0.12, "CER_SHADE")
    g.box(x - 0.035, x + 0.035, Y(0.003), Y(0.07), z0 + 1.06, z0 + 1.16, "CHROME")
    g.cyl((x, Y(0.04), z0 + 1.06), (x, Y(0.04), z0 + 1.02), 0.009, "CHROME")


def fx_basin(g, x, yf, sg, z0, counter=True):
    def Y(d):
        return yf + sg * d
    cy = Y(0.27)
    top = z0 + 0.84
    if counter:
        g.cone((x, cy, z0 + 0.66), (x, cy, z0 + 0.80), 0.15, 0.20, "CERAMIC")
        g.cyl((x, cy, top), (x, cy, top + 0.003), 0.175, "CER_SHADE")
        bot = z0 + 0.66
    else:
        g.box(x - 0.25, x + 0.25, Y(0.003), Y(0.47), z0 + 0.70, top, "CERAMIC")
        g.cyl((x, cy, top), (x, cy, top + 0.003), 0.17, "CER_SHADE")
        bot = z0 + 0.70
    g.cyl((x, Y(0.08), top), (x, Y(0.08), top + 0.15), 0.022, "CHROME")
    g.cyl((x, Y(0.08), top + 0.135), (x, Y(0.20), top + 0.135), 0.011, "CHROME")
    g.box(x - 0.008, x + 0.008, Y(0.03), Y(0.10), top + 0.15, top + 0.163, "CHROME")
    g.cyl((x, cy, bot), (x, cy, z0 + 0.57), 0.016, "CHROME")
    g.cyl((x, cy, z0 + 0.57), (x, cy, z0 + 0.44), 0.032, "CHROME")
    for dx in (-0.08, 0.08):
        g.cyl((x + dx, Y(0.003), z0 + 0.60), (x + dx, Y(0.055), z0 + 0.60), 0.013, "CHROME")
        g.cyl((x + dx, Y(0.045), z0 + 0.613), (x + dx * 0.3, Y(0.08), z0 + 0.80), 0.005, "CHROME")


def fx_sink(g, x, yf, sg, z0):
    def Y(d):
        return yf + sg * d
    g.box(x - 0.30, x + 0.30, Y(0.003), Y(0.45), z0 + 0.62, z0 + 0.87, "CERAMIC")
    g.box(x - 0.26, x + 0.26, Y(0.04), Y(0.41), z0 + 0.87, z0 + 0.874, "CER_SHADE")
    for dx in (-0.22, 0.22):
        g.box(x + dx - 0.02, x + dx + 0.02, Y(0.003), Y(0.40), z0 + 0.58, z0 + 0.62, "FRAME")
    for dx in (-0.10, 0.10):
        g.cyl((x + dx, Y(0.003), z0 + 1.02), (x + dx, Y(0.11), z0 + 1.02), 0.016, "CHROME")
        g.cyl((x + dx, Y(0.10), z0 + 1.02), (x + dx, Y(0.10), z0 + 0.94), 0.009, "CHROME")
        g.cyl((x + dx, Y(0.06), z0 + 1.035), (x + dx, Y(0.06), z0 + 1.07), 0.006, "HANDLE")
    g.cyl((x, Y(0.22), z0 + 0.62), (x, Y(0.22), z0 + 0.44), 0.035, "TRAP")


def eq_tank(g):
    g.box(22.30, 24.30, 34.80, 36.30, 24.15, 25.65, "TANK")
    for xr in (22.80, 23.30, 23.80):
        g.box(xr - 0.015, xr + 0.015, 34.785, 34.80, 24.15, 25.65, "TANK_RIB")
        g.box(xr - 0.015, xr + 0.015, 36.30, 36.315, 24.15, 25.65, "TANK_RIB")
    for yr in (35.30, 35.80):
        g.box(22.285, 22.30, yr - 0.015, yr + 0.015, 24.15, 25.65, "TANK_RIB")
        g.box(24.30, 24.315, yr - 0.015, yr + 0.015, 24.15, 25.65, "TANK_RIB")
    g.box(22.60, 23.20, 35.20, 35.80, 25.65, 25.69, "EQ_PANEL")
    g.cyl((23.90, 35.10, 25.65), (23.90, 35.10, 25.85), 0.04, "TANK_RIB")
    g.cyl((23.90, 35.10, 25.85), (23.90, 35.10, 25.90), 0.08, "TANK_RIB")
    for yb in (34.95, 35.55, 36.15):
        g.box(22.25, 24.35, yb - 0.05, yb + 0.05, 24.003, 24.15, "STEEL")


def eq_booster(g):
    g.box(22.35, 23.95, 36.95, 37.80, 24.003, 24.20, "STEEL")
    for px in PUMP_X:
        g.cyl((px, 37.375, 24.20), (px, 37.375, 24.70), 0.085, "EQ_BODY")
        g.cyl((px, 37.375, 24.70), (px, 37.375, 25.02), 0.095, "EQ_MOTOR")
        g.cyl((px, 37.375, 25.02), (px, 37.375, 25.09), 0.075, "EQ_DARK")
    g.cyl((23.80, 37.40, 24.20), (23.80, 37.40, 24.58), 0.10, "EQ_PANEL")
    g.box(22.38, 22.78, 37.74, 37.80, 24.25, 24.95, "EQ_PANEL")
    for y, r in ((37.10, r_out("DCW", 50, True)), (37.65, r_out("DCW", 50, True))):
        g.box(23.23, 23.27, y - 0.02, y + 0.02, 24.20, 24.40 - r - 0.002, "STEEL")


def eq_calorifier(g):
    g.box(22.95, 24.05, 39.65, 40.75, 24.003, 24.15, "CONCRETE")
    for ang in (90, 210, 330):
        lx = 23.50 + 0.30 * math.cos(math.radians(ang))
        ly = 40.20 + 0.30 * math.sin(math.radians(ang))
        g.box(lx - 0.03, lx + 0.03, ly - 0.03, ly + 0.03, 24.15, 24.32, "STEEL")
    g.cyl((23.50, 40.20, 24.30), (23.50, 40.20, 26.05), 0.42, "CALORIFIER", seg=24)
    g.cone((23.50, 40.20, 26.05), (23.50, 40.20, 26.22), 0.42, 0.20, "CALORIFIER", seg=24)
    g.cyl((23.50, 40.20, 26.22), (23.50, 40.20, 26.26), 0.20, "EQ_DARK", seg=24)
    for zb in (25.30, 25.95):
        g.cyl((23.50, 40.20, zb), (23.50, 40.20, zb + 0.04), 0.425, "EQ_DARK", seg=24)
    g.cyl((23.08, 40.20, 24.75), (23.00, 40.20, 24.75), 0.11, "STEEL")
    g.box(22.93, 23.00, 40.05, 40.35, 24.60, 24.90, "EQ_PANEL")


# =============================================================================
# 8. BUILDERS
# =============================================================================
def add_box_zone(pl, typ, cat, sys_, box, side, mir, coll, extra, level, mat):
    g = Geo()
    g.box(*box, mat)
    pl.add(typ, cat, sys_, g, side, mir, coll, size=f"{box[1] - box[0]:.2f} x {box[3] - box[2]:.2f} x "
           f"{box[5] - box[4]:.2f} m", extra=extra, level=level, phase="COORDINATION")


def build_core_side(pl, site, side):
    mir = (side == "E", False)
    codes = [lv["code"] for lv in site.occ]
    ffl = {lv["code"]: lv["elevation"] for lv in site.occ}

    # --- soil stack: tee per floor, rodding eye per floor, long-radius base bend, AAV head
    net = f"SAN-{side}-STACK"
    items = []
    for c in codes:
        items.append(("tee", (X_SAN, Y_SAN, ffl[c] + DRN_Z1), (-1, 0, 0), "SAN", 100, f"SAN-{side}-{c}"))
        items.append(("access", (X_SAN, Y_SAN, ffl[c] + 1.0), (1, 0, 0)))
    route(pl, [(X_SAN, Y_SAN, Z_STACK_TOP), (X_SAN, Y_SAN, Z_LOW), (X_SAN, 39.10, Z_LOW)], "SAN", 100, net,
          "RISER", mir, side, items, radius=0.22, phase="RISERS")
    end_piece(pl, (X_SAN, 39.10, Z_LOW), (0, 1, 0), "SAN", 100, net, "RISER", mir, side,
              "End Cap (below-ground connection by others)", "RISERS")
    g = Geo()
    g.cyl((X_SAN, Y_SAN, Z_STACK_TOP), (X_SAN, Y_SAN, Z_STACK_TOP + 0.06), 0.06, "P:SAN")
    g.cyl((X_SAN, Y_SAN, Z_STACK_TOP + 0.06), (X_SAN, Y_SAN, Z_STACK_TOP + 0.17), 0.075, "AAV")
    g.cone((X_SAN, Y_SAN, Z_STACK_TOP + 0.17), (X_SAN, Y_SAN, Z_STACK_TOP + 0.21), 0.075, 0.03, "AAV")
    pl.add("Air Admittance Valve (Stack Head)", "Pipe Accessory", "SAN", g, side, mir, "RISER", "DN100", 100,
           links=(net,), phase="RISERS")

    # --- water risers (indoor) + roof plant routes (outdoor)
    for s in ("MCW", "DCW", "DHW", "DHWR"):
        x, dn = X_R[s], DN_R[s]
        net = f"{s}-{side}-RISER"
        z_bot = Z_LOW + 0.05 if s == "MCW" else site.zw(codes[0]) - 0.30
        items = []
        if s == "MCW":
            items.append(("valve", (x, Y_R, -0.40), "Isolation Valve (Ball)"))
        else:
            for c in codes:
                items.append(("tee", (x, Y_R, site.zw(c)), (0, 1, 0), s, DN_F[s], f"{s}-{side}-{c}"))
        route(pl, [(x, Y_R, z_bot), (x, Y_R, Z_RF), (x, YK_RF[s], Z_RF), (X_JOINT, YK_RF[s], Z_RF)], s, dn, net,
              "RISER", mir, side, items, phase="RISERS")
        route(pl, [(X_JOINT, YK_RF[s], Z_RF)] + ROOF_PATH[s], s, dn, net, "ROOF", mir, side, roof_items(s, side),
              outdoor=True, stands=True, stand_ok=_stand_ok, phase="ROOF_PLANT")
        if s == "MCW":
            end_piece(pl, (x, Y_R, z_bot), (0, 0, -1), s, dn, net, "RISER", mir, side,
                      "Capped Connection (incoming main by others)", "RISERS")
        else:
            end_piece(pl, (x, Y_R, z_bot), (0, 0, -1), s, dn, net, "RISER", mir, side, "Drain Valve (Riser Base)",
                      "RISERS")
    end_piece(pl, (22.80, 37.65, 24.40), (-1, 0, 0), "DCW", 50, f"DCW-{side}-RISER", "ROOF", mir, side,
              "End Cap", "ROOF_PLANT", outdoor=True)   # booster discharge manifold end

    # --- booster suction manifold, pump connections, calorifier cold feed
    suc = f"DCW-{side}-SUC"
    ro50 = r_out("DCW", 50, True)
    items = [("valve", (22.70, 36.62, 24.40), "Isolation Valve (Ball)")]
    items += [("tee", (px, 37.10, 24.40), (0, 1, 0), "DCW", 40, f"DCW-{side}-P{k}S") for k, px in enumerate(PUMP_X, 1)]
    route(pl, [(22.70, 36.29, 24.40), (22.70, 37.10, 24.40), (23.75, 37.10, 24.40)], "DCW", 50, suc, "ROOF", mir,
          side, items, outdoor=True, phase="ROOF_PLANT")
    end_piece(pl, (23.75, 37.10, 24.40), (1, 0, 0), "DCW", 50, suc, "ROOF", mir, side, "End Cap", "ROOF_PLANT",
              outdoor=True)
    for k, px in enumerate(PUMP_X, 1):
        route(pl, [(px, 37.10 + ro50 + 0.015, 24.40), (px, 37.30, 24.40)], "DCW", 40, f"DCW-{side}-P{k}S", "ROOF",
              mir, side, outdoor=True, phase="ROOF_PLANT")
        route(pl, [(px, 37.45, 24.40), (px, 37.65 - ro50 - 0.015, 24.40)], "DCW", 40, f"DCW-{side}-P{k}D", "ROOF",
              mir, side, outdoor=True, phase="ROOF_PLANT")
    cf = f"DCW-{side}-CF"
    route(pl, [stub_end("DCW", 50, (24.55, 37.90, Z_RF), (-1, 0, 0), True), (23.20, 37.90, Z_RF),
               (23.20, 39.55, Z_RF), (23.20, 39.55, 24.45), (23.20, 39.95, 24.45)], "DCW", 32, cf, "ROOF", mir, side,
          [("valve", (23.80, 37.90, Z_RF), "Isolation Valve (Ball)"), ("valve", (23.20, 38.70, Z_RF), "Check Valve")],
          outdoor=True, stands=True, stand_ok=_stand_ok, phase="ROOF_PLANT")

    # --- roof plant equipment
    for typ, fn, links, size in (
            ("Cold Water Storage Tank (GRP Sectional)", eq_tank, (f"MCW-{side}-RISER", suc), "2.0 x 1.5 x 1.5 m"),
            ("Booster Set (Twin Vertical Multistage)", eq_booster,
             (suc, f"DCW-{side}-RISER") + tuple(f"DCW-{side}-P{k}{t}" for k in (1, 2) for t in "SD"), "2 pumps"),
            ("DHW Storage Calorifier (Electric)", eq_calorifier,
             (cf, f"DHW-{side}-RISER", f"DHWR-{side}-RISER"), "D 0.84 x 1.95 m")):
        g = Geo()
        fn(g)
        pl.add(typ, "Mechanical Equipment", "EQ", g, side, mir, "PLANT", size=size, links=links, phase="ROOF_PLANT")

    # --- riser brackets: one per floor (+ roof level for the water risers)
    for c in codes:
        z = ffl[c] + 0.60
        pipes = [(X_R[s], Y_R, r_out(s, DN_R[s]), f"{s}-{side}-RISER") for s in X_R
                 if s == "MCW" or z > site.zw(codes[0]) - 0.30]
        riser_bracket(pl, side, mir, z, pipes, 25.35, 37.91, c)
        riser_bracket(pl, side, mir, z, [(X_SAN, Y_SAN, r_out("SAN", 100), f"SAN-{side}-STACK")], 25.35, Y_SAN, c)
    riser_bracket(pl, side, mir, 24.30, [(X_R[s], Y_R, r_out(s, DN_R[s]), f"{s}-{side}-RISER") for s in X_R],
                  25.35, 37.91, "RF")

    # --- coordination: Stage 05 fire-protection space + proposed roof-level core opening
    add_box_zone(pl, "Reserved Zone - Fire Protection (Stage 05)", "Coordination Zone", "RSV",
                 (26.55, 29.20, 37.85, 39.15, Z_LOW, 27.40), side, mir, "RSV",
                 {"note": f"PLB-{side} shaft space kept free of plumbing for sprinkler / wet-riser mains"},
                 "L01-RF", "RSV_FP")
    add_box_zone(pl, "Proposed Opening - Core Wall (Roof Level)", "Builder's Work (Proposed)", "BWO",
                 (25.03, 25.37, 37.98, 38.70, 24.78, 25.02), side, mir, "BWO",
                 {"purpose": "MCW, DCW, DHW, DHWR between the PLB shaft and the roof plant",
                  "host": "RF_CORE_Walls", "status": "proposed, awaiting approval"}, "RF", "BWO")


def roof_items(s, side):
    if s == "MCW":
        return [("valve", (24.75, 37.40, Z_RF), "Isolation Valve (Ball)"), ("valve", (24.75, 36.80, Z_RF), "Check Valve")]
    if s == "DCW":
        its = [("tee", (24.55, 37.90, Z_RF), (-1, 0, 0), "DCW", 32, f"DCW-{side}-CF"),
               ("valve", (24.25, 37.65, 24.40), "Isolation Valve (Ball)"), ("valve", (23.90, 37.65, 24.40), "Check Valve")]
        its += [("tee", (px, 37.65, 24.40), (0, -1, 0), "DCW", 40, f"DCW-{side}-P{k}D") for k, px in enumerate(PUMP_X, 1)]
        return its
    if s == "DHW":
        return [("valve", (24.25, 39.50, Z_RF), "Isolation Valve (Ball)")]
    return [("valve", (24.45, 38.95, Z_RF), "Isolation Valve (Ball)"), ("pump", (24.45, 39.40, Z_RF)),
            ("valve", (24.45, 39.85, Z_RF), "Check Valve")]


def _stand_ok(p):
    return p.x < 24.85


def zb_at(F, x):
    return F + DRN_Z0 + (x - DRN_X0) * (DRN_Z1 - DRN_Z0) / (DRN_X1 - DRN_X0)


def build_block(pl, site, side, lv):
    code, F = lv["code"], lv["elevation"]
    zn = site.next_z[code]
    z_w, ceil = site.zw(code), zn - 1.10
    mir = (side == "E", False)
    x_e = X_E_DHW[side]
    top_cw = F + Z_HDR - r_out("DCW", 32) - 0.015
    top_hw = F + Z_HDR - r_out("DHW", 25) - 0.015
    cw, hw, drn = [], [], []      # connections
    basins_counter = []
    forbid = []

    for kind, x in BLOCK_FIX[side]:
        fid = f"FIX-{side}-{code}-{kind}-{x:.2f}"
        g = Geo()
        if kind in ("WC", "WC_ACC"):
            north = kind == "WC"
            fx_wc(g, x, Y_N if north else Y_S, 1 if north else -1, F, accessible=not north)
            cw.append((x, "cistern_n" if north else "cistern_s", fid))
            drn.append((x, "wc_n" if north else "wc_s", 100, fid))
            if not north:
                forbid.append((x - 0.27, x + 0.27))
        elif kind == "URINAL":
            fx_urinal(g, x, Y_S, -1, F)
            cw.append((x, "urinal", fid))
            drn.append((x, Y_S - 0.06, 50, fid))
        elif kind in ("BASIN", "BASIN_ACC"):
            fx_basin(g, x, Y_S, -1, F, counter=kind == "BASIN")
            cw.append((x - 0.08, "basin", fid))
            hw.append((x + 0.08, "basin", fid))
            drn.append((x, Y_S - 0.27, 40, fid))
            if kind == "BASIN":
                basins_counter.append((x, fid))
        else:  # cleaner's sink
            fx_sink(g, x, Y_N, 1, F)
            cw.append((x - 0.10, "tap_n", fid))
            hw.append((x + 0.10, "tap_n", fid))
            drn.append((x, Y_N + 0.22, 50, fid))
        pl.add(FIX_TYPE[kind], "Plumbing Fixture", "FIX", g, side, mir, "FIX", links=(fid,), phase="FIXTURES",
               extra={"fixture": kind})
    if basins_counter:
        xs = [b[0] for b in basins_counter]
        g = Geo()
        x0, x1 = min(xs) - 0.40, max(xs) + 0.40
        g.box(x0, x1, Y_S - 0.003, Y_S - 0.55, F + 0.80, F + 0.84, "COUNTER")
        g.box(x0, x1, Y_S - 0.53, Y_S - 0.55, F + 0.72, F + 0.80, "COUNTER")
        pl.add("Vanity Counter", "Plumbing Fixture", "FIX", g, side, mir, "FIX", links=[b[1] for b in basins_counter],
               phase="FIXTURES", size=f"{x1 - x0:.2f} x 0.55 m")

    # --- water: shaft tee -> existing PLB opening -> drop in the boxing -> chase header
    hdr_items = {"DCW": [("valve", (25.50, YK_F["DCW"], z_w), "Isolation Valve (Ball)")],
                 "DHW": [("valve", (25.70, YK_F["DHW"], z_w), "Isolation Valve (Ball)")],
                 "DHWR": [("valve", (25.55, YK_F["DHWR"], z_w), "Isolation Valve (Ball)"),
                          ("valve", (25.85, YK_F["DHWR"], z_w), "Circulation Balancing Valve"),
                          ("valve", (x_e + 0.30, Y_HDR["DHWR"], F + Z_HDR), "Thermostatic Circulation Valve")]}
    tails = []
    for k, (x, kind, fid) in enumerate(cw):
        tnet = f"DCW-{side}-{code}-T{k + 1}"
        hdr_items["DCW"].append(("tee", (x, Y_HDR["DCW"], F + Z_HDR), (0, 0, -1), "DCW", 15, tnet))
        tails.append(("DCW", x, kind, fid, tnet))
        forbid.append((x - 0.09, x + 0.09))
    for k, (x, kind, fid) in enumerate(hw):
        tnet = f"DHW-{side}-{code}-T{k + 1}"
        hdr_items["DHW"].append(("tee", (x, Y_HDR["DHW"], F + Z_HDR), (0, 0, -1), "DHW", 15, tnet))
        tails.append(("DHW", x, kind, fid, tnet))
        forbid.append((x - 0.09, x + 0.09))
    ends = {"DCW": [(DCW_END, Y_HDR["DCW"], F + Z_HDR)],
            "DHW": [(x_e, Y_HDR["DHW"], F + Z_HDR), (x_e, 38.74, F + Z_HDR)],
            "DHWR": [(x_e, Y_HDR["DHWR"], F + Z_HDR), (x_e, 38.755, F + Z_HDR)]}
    for s in ("DCW", "DHW", "DHWR"):
        start = stub_end(s, DN_R[s], (X_R[s], Y_R, z_w), (0, 1, 0))
        pts = [start, (X_R[s], YK_F[s], z_w), (X_DROP[s], YK_F[s], z_w), (X_DROP[s], Y_HDR[s], z_w),
               (X_DROP[s], Y_HDR[s], F + Z_HDR)] + ends[s]
        route(pl, pts, s, DN_F[s], f"{s}-{side}-{code}", "WATER", mir, side, hdr_items[s],
              phase="FLOOR_DISTRIBUTION")
    end_piece(pl, (DCW_END, Y_HDR["DCW"], F + Z_HDR), (-1, 0, 0), "DCW", 32, f"DCW-{side}-{code}", "WATER", mir,
              side, "End Cap", "FLOOR_DISTRIBUTION")
    g = Geo()
    g.cone((x_e, 38.74, F + Z_HDR), (x_e, 38.755, F + Z_HDR), r_out("DHW", 25), r_out("DHWR", 15), "I:DHWR")
    pl.add("Reducer", "Pipe Fitting", "DHWR", g, side, mir, "WATER", "DN25 x DN15", 25,
           links=(f"DHW-{side}-{code}", f"DHWR-{side}-{code}"), phase="FLOOR_DISTRIBUTION")

    for s, x, kind, fid, tnet in tails:
        y_h = Y_HDR[s]
        t0 = (x, y_h, top_cw if s == "DCW" else top_hw)
        if kind == "cistern_n":
            pts = [t0, (x, y_h, F + 1.16), (x, 38.84, F + 1.16), (x, 38.84, F + 1.105)]
            its = [("valve", (x, 38.70, F + 1.16), "Isolation Valve (Ball)", (1, 0, 0))]
        elif kind == "cistern_s":
            pts, its = [t0, (x, y_h, F + 1.105)], []
        elif kind == "urinal":
            pts, its = [t0, (x, y_h, F + 1.10), (x, Y_S - 0.01, F + 1.10)], []
        elif kind == "basin":
            pts, its = [t0, (x, y_h, F + 0.60), (x, Y_S - 0.01, F + 0.60)], []
        else:  # tap_n (cleaner's sink, wall taps)
            pts, its = [t0, (x, y_h, F + 1.02), (x, Y_N + 0.01, F + 1.02)], []
        el0 = len(pl.els)
        route(pl, pts, s, 15, tnet, "WATER", mir, side, its, phase="FLOOR_DISTRIBUTION")
        for el in pl.els[el0:]:
            el["links"].add(fid)

    # --- soil branch in the chase (falls ~1.4 % to the stack) + connectors / wastes
    bnet = f"SAN-{side}-{code}"
    items = []
    for k, (x, kind, dn, fid) in enumerate(drn):
        cnet = f"SAN-{side}-{code}-C{k + 1}"
        zb = zb_at(F, x)
        if kind in ("wc_n", "wc_s"):
            sg = 1 if kind == "wc_n" else -1
            items.append(("tee", (x, Y_DRN, zb), (0, sg, 0), "SAN", 100, cnet))
            yf = Y_N if sg > 0 else Y_S
            pts = [(x, yf + sg * 0.10, zb), (x, Y_DRN + sg * (r_out("SAN", 100) + 0.015), zb)]
            route(pl, pts, "SAN", 100, cnet, "DRAIN", mir, side, phase="FLOOR_DISTRIBUTION")
        else:
            items.append(("tee", (x, Y_DRN, zb), (0, 0, 1), "SAN", dn, cnet))
            pts = [(x, kind, F + 0.48), (x, Y_DRN, F + 0.48), (x, Y_DRN, zb + r_out("SAN", 100) + 0.015)]
            route(pl, pts, "SAN", dn, cnet, "DRAIN", mir, side, phase="FLOOR_DISTRIBUTION")
            forbid.append((x - 0.08, x + 0.08))
        for el in pl.els:
            if cnet in el["links"] and len(el["links"]) == 1:
                el["links"].add(fid)
    route(pl, [(DRN_X0, Y_DRN, F + DRN_Z0), (DRN_X1, Y_DRN, F + DRN_Z1)], "SAN", 100, bnet, "DRAIN", mir, side,
          items, phase="FLOOR_DISTRIBUTION")
    end_piece(pl, (DRN_X0, Y_DRN, F + DRN_Z0), (-1, 0, 0), "SAN", 100, bnet, "DRAIN", mir, side,
              "Cleaning Eye (End Cap)", "FLOOR_DISTRIBUTION")

    # --- supports in the chase: struts + arms + clips under the headers, saddles under the soil branch
    hdr_span = {"DCW": (DCW_END, X_DROP["DCW"]), "DHW": (x_e, X_DROP["DHW"]), "DHWR": (x_e, X_DROP["DHWR"])}
    for xs in greedy_positions(DCW_END + 0.04, CHASE_X1 - 0.10, forbid, 1.2):
        g = Geo()
        g.box(xs - 0.015, xs + 0.015, 38.605, 38.635, F + 0.005, F + 1.184, "SUP")
        g.box(xs - 0.02, xs + 0.02, 38.52, 38.86, F + 1.184, F + 1.214, "SUP")
        nets = []
        for s, (a, b) in hdr_span.items():
            if a + 0.05 < xs < b - 0.05:
                g.ring((xs, Y_HDR[s], F + Z_HDR), (1, 0, 0), r_out(s, DN_F[s]) + 0.004, 0.025, "SUP_DARK")
                nets.append(f"{s}-{side}-{code}")
        pl.add("Chase Support Frame (Strut + Arm + Clips)", "Pipe Support", "SUP", g, side, mir, "SUP", links=nets,
               phase="SUPPORTS")
    tee_zones = [(x - 0.13, x + 0.13) for x, _, _, _ in drn]
    ro = r_out("SAN", 100)
    for xs in greedy_positions(DRN_X0 + 0.10, CHASE_X1 - 0.05, tee_zones, 1.0):
        zb = zb_at(F, xs)
        g = Geo()
        g.box(xs - 0.03, xs + 0.03, Y_DRN - 0.035, Y_DRN + 0.035, F + 0.005, zb - ro - 0.002, "SUP")
        g.ring((xs, Y_DRN, zb), (1, 0, 0), ro + 0.004, 0.025, "SUP_DARK")
        pl.add("Pipe Saddle Support", "Pipe Support", "SUP", g, side, mir, "SUP", links=(bnet,), phase="SUPPORTS")
    zm = 0.5 * (F + Z_HDR + z_w)
    g = Geo()
    g.box(24.555, BOX_X1 - 0.002, 38.505, 38.525, zm - 0.02, zm + 0.02, "SUP")
    for s in ("DCW", "DHW", "DHWR"):
        r = r_out(s, DN_F[s])
        g.ring((X_DROP[s], Y_HDR[s], zm), (0, 0, 1), r + 0.004, 0.03, "SUP_DARK")
        g.box(X_DROP[s] - 0.008, X_DROP[s] + 0.008, 38.525, Y_HDR[s] - r - 0.004, zm - 0.01, zm + 0.01, "SUP_DARK")
    pl.add("Drop Bracket (Channel + Clamps)", "Pipe Support", "SUP", g, side, mir, "SUP",
           links=[f"{s}-{side}-{code}" for s in ("DCW", "DHW", "DHWR")], phase="SUPPORTS")

    # --- duct panels (visual context, semi-transparent)
    g = Geo()
    z0, z1 = F + 0.005, F + CHASE_H
    g.box(CHASE_X0, CHASE_X1, Y_S, Y_S + 0.02, z0, z1, "PANEL")
    g.box(CHASE_X0, CHASE_X1, Y_N - 0.02, Y_N, z0, z1, "PANEL")
    g.box(CHASE_X0 - 0.02, CHASE_X0, Y_S, Y_N, z0, z1, "PANEL")
    g.box(CHASE_X0 - 0.02, CHASE_X1, Y_S, Y_N, z1, z1 + 0.02, "PANEL")
    g.box(CHASE_X1, BOX_X1, Y_S, Y_S + 0.02, z0, ceil, "PANEL")
    g.box(CHASE_X1, BOX_X1, Y_N - 0.02, Y_N, z0, ceil, "PANEL")
    g.box(CHASE_X1 - 0.02, CHASE_X1, Y_S, Y_N, z1 + 0.02, ceil, "PANEL")
    pl.add("Duct Panel Assembly (IPS)", "Architectural Context", "IPS", g, side, mir, "IPS", phase="CONTEXT",
           size=f"chase {CHASE_X1 - CHASE_X0:.2f} x {Y_N - Y_S:.2f} x {CHASE_H:.2f} m + boxing to ceiling")

    add_box_zone(pl, "Proposed Opening - Core Wall (Soil Branch)", "Builder's Work (Proposed)", "BWO",
                 (25.03, 25.37, 38.55, 38.85, F + 0.04, F + 0.30), side, mir, "BWO",
                 {"purpose": "SAN DN100 soil branch from the toilet chase to the stack",
                  "host": f"{code}_CORE_Walls", "status": "proposed, awaiting approval"}, code, "BWO")


def build_rainwater(pl, site, q):
    mir = (q[1] == "E", q[0] == "N")
    net = f"RW-{q}"
    codes = [lv["code"] for lv in site.occ]
    ffl = {lv["code"]: lv["elevation"] for lv in site.occ}
    ox, oy = RW_OUT
    items = [("access", (RW_X, RW_Y, ffl[c] + 1.0), (1, 0, 0)) for c in codes]
    route(pl, [(ox, oy, 23.80), (ox, oy, RW_Z_RUN), (RW_X, oy, RW_Z_RUN), (RW_X, RW_Y, RW_Z_RUN), (RW_X, RW_Y, Z_LOW),
               (RW_X, 2.10, Z_LOW)], "RW", 100, net, "RW", mir, q, items, radius={4: 0.22}, phase="RAINWATER")
    end_piece(pl, (RW_X, 2.10, Z_LOW), (0, -1, 0), "RW", 100, net, "RW", mir, q,
              "End Cap (below-ground connection by others)", "RAINWATER")
    g = Geo()
    g.cyl((ox, oy, 23.80), (ox, oy, 24.003), 0.085, "OUTLET")
    g.cyl((ox, oy, 24.003), (ox, oy, 24.02), 0.14, "OUTLET")
    g.cone((ox, oy, 24.02), (ox, oy, 24.16), 0.12, 0.05, "OUTLET")
    pl.add("Roof Outlet (Gravity, Leaf Guard)", "Pipe Accessory", "RW", g, q, mir, "RW", "DN100", 100,
           links=(net,), phase="RAINWATER")
    ro = r_out("RW", 100)
    for c in codes:
        z = ffl[c] + 0.60
        riser_bracket(pl, q, mir, z, [(RW_X, RW_Y, ro, net)], 12.80, RW_Y, c, coll="RW")
    g = Geo()
    g.ring((RW_X, 3.26, RW_Z_RUN), (0, 1, 0), ro + 0.004, 0.025, "SUP_DARK")
    g.cyl((RW_X, 3.26, RW_Z_RUN + ro + 0.004), (RW_X, 3.26, 23.748), 0.005, "SUP_DARK")
    pl.add("Pipe Hanger (Rod + Clip)", "Pipe Support", "SUP", g, q, mir, "RW", links=(net,), phase="RAINWATER")
    add_box_zone(pl, "Proposed Opening - Roof Slab (Rainwater Outlet)", "Builder's Work (Proposed)", "BWO",
                 (ox - 0.13, ox + 0.13, oy - 0.13, oy + 0.13, 23.70, 24.05), q, mir, "BWO",
                 {"purpose": "roof outlet + DN100 tail through the roof slab", "host": "RF_SLAB",
                  "status": "proposed, awaiting approval"}, "RF", "BWO")


def build(site):
    pl = Plan(site)
    for side in ("W", "E"):
        build_core_side(pl, site, side)
        for lv in site.occ:
            build_block(pl, site, side, lv)
    for q in ("SW", "NW", "SE", "NE"):
        build_rainwater(pl, site, q)
    return pl


# =============================================================================
# 9. MATERIALS, COLLECTIONS, OBJECTS
# =============================================================================
def make_material(name, rgb, rough=0.5, metal=0.0, spec=0.4, emit=0.0, alpha=1.0):
    """Same node set-up as the Stage 2 / 3 materials (Principled BSDF + viewport colour)."""
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    if m.node_tree is None:
        m.use_nodes = True
    nt = m.node_tree
    bsdf = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None:
        nt.nodes.clear()
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        nt.links.new(bsdf.outputs[0], nt.nodes.new("ShaderNodeOutputMaterial").inputs[0])
    for key, val in (("Base Color", (*rgb, 1)), ("Roughness", rough), ("Metallic", metal),
                     ("Specular IOR Level", spec), ("Emission Color", (*rgb, 1)), ("Emission Strength", emit),
                     ("Alpha", alpha)):
        if key in bsdf.inputs:
            bsdf.inputs[key].default_value = val
    m.diffuse_color = (*rgb, alpha)
    m.roughness, m.metallic = rough, metal
    if alpha < 1.0:
        for attr, val in (("surface_render_method", "BLENDED"), ("blend_method", "BLEND")):
            with contextlib.suppress(AttributeError, TypeError):
                setattr(m, attr, val)
        with contextlib.suppress(AttributeError):
            m.use_backface_culling = False
    return m


def build_materials():
    M = {}
    for s, (_, c, _, _) in SYSTEMS.items():
        if c is None:
            continue
        rgb = srgb(*c)
        M["I:" + s] = make_material(f"PLB_{s}_Insulated", rgb, rough=0.6)
        M["P:" + s] = make_material(f"PLB_{s}_Pipe", rgb, rough=0.45, metal=0.1)
        M["V:" + s] = make_material(f"PLB_{s}_Valve", tuple(v * 0.55 for v in rgb), rough=0.35, metal=0.5)
    for key, name, c, kw in (
            ("CERAMIC", "PLB_Ceramic_White", (244, 244, 240), {"rough": 0.18, "spec": 0.6}),
            ("CER_SHADE", "PLB_Ceramic_Bowl", (214, 218, 220), {"rough": 0.2}),
            ("SEAT", "PLB_Seat_White", (236, 236, 232), {"rough": 0.35}),
            ("CHROME", "PLB_Chrome", (205, 210, 216), {"rough": 0.12, "metal": 1.0}),
            ("COUNTER", "PLB_Vanity_Counter", (58, 60, 64), {"rough": 0.3}),
            ("CISTERN", "PLB_Concealed_Cistern", (200, 206, 212), {"rough": 0.5}),
            ("FRAME", "PLB_Fixture_Frame_Steel", (110, 114, 120), {"rough": 0.4, "metal": 0.6}),
            ("TRAP", "PLB_Trap_PP", (225, 225, 222), {"rough": 0.5}),
            ("PANEL", "PLB_Duct_Panel_IPS", (222, 224, 226), {"rough": 0.5, "alpha": 0.28}),
            ("SUP", "PLB_Support_Galvanised", (150, 154, 158), {"rough": 0.4, "metal": 0.6}),
            ("SUP_DARK", "PLB_Support_Clamp", (70, 72, 76), {"rough": 0.5, "metal": 0.5}),
            ("STEEL", "PLB_Steel", (120, 124, 130), {"rough": 0.35, "metal": 0.7}),
            ("HANDLE", "PLB_Valve_Handle", (28, 30, 34), {"rough": 0.5}),
            ("TANK", "PLB_Tank_GRP", (150, 172, 182), {"rough": 0.55}),
            ("TANK_RIB", "PLB_Tank_GRP_Rib", (120, 142, 152), {"rough": 0.55}),
            ("EQ_BODY", "PLB_Equipment_Casing", (214, 217, 220), {"rough": 0.42, "metal": 0.2}),
            ("EQ_MOTOR", "PLB_Equipment_Motor", (40, 70, 130), {"rough": 0.45, "metal": 0.3}),
            ("EQ_DARK", "PLB_Equipment_Dark", (40, 42, 46), {"rough": 0.5, "metal": 0.3}),
            ("EQ_PANEL", "PLB_Equipment_Panel", (236, 237, 238), {"rough": 0.4}),
            ("CALORIFIER", "PLB_Calorifier_Casing", (232, 232, 228), {"rough": 0.35, "metal": 0.15}),
            ("CONCRETE", "PLB_Plinth_Concrete", (170, 170, 165), {"rough": 0.8}),
            ("OUTLET", "PLB_Roof_Outlet_CastIron", (45, 47, 50), {"rough": 0.5, "metal": 0.4}),
            ("AAV", "PLB_Air_Admittance_Valve", (90, 92, 96), {"rough": 0.5}),
            ("RSV_FP", "PLB_Reserve_FireProtection_S05", (214, 32, 32), {"rough": 0.6, "alpha": 0.14}),
            ("BWO", "PLB_BuildersWork_Proposed", (240, 170, 40), {"rough": 0.6, "alpha": 0.30})):
        M[key] = make_material(name, srgb(*c), **kw)
    M["MK"] = make_material("PLB_Clash_Marker", (1.0, 0.03, 0.02), rough=0.5, emit=2.5)
    return M


COLL = OrderedDict([("PLANT", "PLB_00_ROOF_PLANT"), ("ROOF", "PLB_01_ROOF_PIPEWORK"), ("RISER", "PLB_02_RISERS"),
                    ("ROOF_SUP", "PLB_03_ROOF_SUPPORTS"), ("RISER_SUP", "PLB_04_RISER_SUPPORTS"),
                    ("RW", "PLB_05_RAINWATER")])
LEVEL_SUB = OrderedDict([("WATER", "WATER"), ("DRAIN", "DRAINAGE"), ("FIX", "FIXTURES"), ("SUP", "SUPPORTS"),
                         ("IPS", "IPS_PANELS")])
COLL_TAIL = OrderedDict([("RSV", "PLB_70_RESERVED_ZONES_STAGE05"), ("BWO", "PLB_93_BUILDERS_WORK_PROPOSED"),
                         ("MK", "PLB_94_CLASH_MARKERS")])


def coll_get(name, parent):
    c = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    if c.name not in parent.children:
        parent.children.link(c)
    return c


def find_lc(lc, name):
    if lc.collection.name == name:
        return lc
    for ch in lc.children:
        r = find_lc(ch, name)
        if r:
            return r
    return None


def build_collections(site):
    root = coll_get(ROOT, bpy.context.scene.collection)
    C = {k: coll_get(v, root) for k, v in COLL.items()}
    for lv in site.occ:
        lc = coll_get(f"PLB_{lv['code']}", root)
        for k, v in LEVEL_SUB.items():
            C[(lv["code"], k)] = coll_get(f"PLB_{lv['code']}_{v}", lc)
    for k, v in COLL_TAIL.items():
        C[k] = coll_get(v, root)
    return C


def camel(t):
    return "".join(w[:1].upper() + w[1:] for w in re.split(r"[^A-Za-z0-9]+", t) if w)


def make_mesh(name, geo, M, origin=(0.0, 0.0, 0.0)):
    keys, idx = [], {}
    for k in geo.m:
        if k not in idx:
            idx[k] = len(keys)
            keys.append(k)
    me = bpy.data.meshes.new(name)
    lt = [len(f) for f in geo.f]
    me.vertices.add(len(geo.v))
    me.loops.add(sum(lt))
    me.polygons.add(len(geo.f))
    ox, oy, oz = origin
    me.vertices.foreach_set("co", [c for x, y, z in geo.v for c in (x - ox, y - oy, z - oz)])
    me.loops.foreach_set("vertex_index", [i for f in geo.f for i in f])
    starts, acc = [], 0
    for n in lt:
        starts.append(acc)
        acc += n
    me.polygons.foreach_set("loop_start", starts)
    me.polygons.foreach_set("material_index", [idx[k] for k in geo.m])
    me.polygons.foreach_set("use_smooth", geo.s)
    me.update(calc_edges=True)
    for k in keys:
        me.materials.append(M[k])
    return me


def make_object(name, geo, M, coll, props, mesh=None, origin=(0.0, 0.0, 0.0)):
    me = mesh or make_mesh(name, geo, M, origin)
    ob = bpy.data.objects.new(name, me)
    ob.location = origin
    coll.objects.link(ob)
    ob["HBC_Stage"] = STAGE
    for k, v in props.items():
        if v is not None:
            ob[k] = v
    return ob


def anchor_of(bb):
    """Object origin at the bottom centre (useful for build-up animation)."""
    return (round(0.5 * (bb[0] + bb[3]), 4), round(0.5 * (bb[1] + bb[4]), 4), round(bb[2], 4))


def geo_key(geo, o):
    ox, oy, oz = o
    h = hashlib.md5()
    h.update(repr([(round(x - ox, 4), round(y - oy, 4), round(z - oz, 4)) for x, y, z in geo.v]).encode())
    h.update(repr((geo.f, geo.m)).encode())
    return h.hexdigest()


def materialize(pl, C, M):
    """One object per element (stable ID); identical geometry shares one mesh (linked instances)."""
    meshes = {}
    for n, el in enumerate(pl.els, 1):
        el["id"] = f"{el['sys']}-{el['side']}-{el['level']}-{n:05d}"
        el["name"] = f"PLB_{camel(el['typ'])}_{el['id']}"
        key = (el["level"], el["coll"]) if el["coll"] in LEVEL_SUB else el["coll"]
        coll = C[key]
        el["collection"] = coll.name
        o = anchor_of(el["bb"])
        gk = geo_key(el["geo"], o)
        me = meshes.get(gk)
        if me is None:
            me = meshes[gk] = make_mesh(el["name"], el["geo"], M, o)
        make_object(el["name"], el["geo"], M, coll, mesh=me, origin=o, props={
            "BIM_ID": el["id"], "BIM_Category": el["cat"], "BIM_Type": el["typ"], "BIM_System": el["sys"],
            "BIM_SystemName": SYSTEMS[el["sys"]][0], "BIM_Level": el["level"], "BIM_Zone": el["side"],
            "BIM_Size": el["size"] or None, "BIM_DN": el["dn"], "BIM_Length_m": el["length"] or None,
            "CAD_Layer": SYSTEMS[el["sys"]][3], "BIM_Phase": el["phase"],
            "BIM_Note": "Proposed - awaiting approval" if el["cat"].startswith("Builder") else None})
    return len(meshes)


# =============================================================================
# 10. CLASH CHECK (new geometry only: against Stages 1-03.3 and between Stage 04 systems)
# =============================================================================
def mesh_world(ob):
    """Evaluated mesh (modifiers); objects in excluded collections (e.g. envelope) fall back to raw data."""
    try:
        oe = ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
        me = oe.to_mesh()
    except (RuntimeError, ReferenceError):
        oe, me = None, None
    if me is None:
        me = ob.data
        me.calc_loop_triangles()
        mw = ob.matrix_world
        return ([mw @ v.co for v in me.vertices], [tuple(t.vertices) for t in me.loop_triangles])
    try:
        me.calc_loop_triangles()
        mw = ob.matrix_world
        co = [0.0] * (len(me.vertices) * 3)
        me.vertices.foreach_get("co", co)
        tri = [0] * (len(me.loop_triangles) * 3)
        me.loop_triangles.foreach_get("vertices", tri)
        return ([mw @ Vector(co[k:k + 3]) for k in range(0, len(co), 3)],
                [tuple(tri[k:k + 3]) for k in range(0, len(tri), 3)])
    finally:
        oe.to_mesh_clear()


def collect_obstacles():
    obs = []
    for rn, kind in PREV_ROOTS.items():
        root = bpy.data.collections.get(rn)
        if not root:
            continue
        for ob in root.all_objects:
            if ob.type != "MESH" or ob.display_type in {"WIRE", "BOUNDS"} or not len(ob.data.polygons):
                continue
            if any(p in c.name for c in ob.users_collection for p in NON_PHYSICAL):
                continue
            vs = [ob.matrix_world @ Vector(c) for c in ob.bound_box]
            bb = [min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs),
                  max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)]
            obs.append({"name": ob.name, "kind": kind, "bb": bb, "bvh": None})
    return obs


def el_bvh(el):
    return BVHTree.FromPolygons(el["geo"].v, el["geo"].f)


def classify(el, pairs, bwo_boxes):
    """'BWO' when every intersecting element face lies inside one proposed opening box."""
    g = el["geo"]
    pts = [g.v[i] for a, _ in pairs for i in g.f[a]]
    for bid, bb in bwo_boxes:
        if all(inside(p, bb, BWO_TOL) for p in pts):
            return "BWO", bid
    return "CLASH", None


def clash_check(pl):
    t0 = time.time()
    obs = collect_obstacles()
    gh = GridHash(2.0)
    for i, o in enumerate(obs):
        gh.insert(i, o["bb"])
    bwo_boxes = [(el["id"], el["bb"]) for el in pl.els if el["cat"].startswith("Builder")]
    skip_ext = ("Coordination Zone", "Builder's Work (Proposed)")
    res = {"existing": [], "bwo": [], "internal": []}
    checked = [el for el in pl.els if el["cat"] not in skip_ext]
    n_pairs = 0
    for el in checked:
        bb = el["bb"]
        cand = [obs[i] for i in gh.query(bb) if aabb_hit(obs[i]["bb"], bb)]
        if not cand:
            continue
        eb = el_bvh(el)
        for o in cand:
            n_pairs += 1
            if o["bvh"] is None:
                vs, tris = mesh_world(bpy.data.objects[o["name"]])
                o["bvh"] = BVHTree.FromPolygons(vs, tris) if tris else False
            if not o["bvh"]:
                continue
            pairs = eb.overlap(o["bvh"])
            if not pairs:
                continue
            cls, bid = classify(el, pairs, bwo_boxes)
            rec = {"element": el["id"], "type": el["typ"], "level": el["level"], "obstacle": o["name"],
                   "discipline": o["kind"], "bwo": bid}
            res["bwo" if cls == "BWO" else "existing"].append(rec)
    # internal
    inner = [el for el in checked if el["cat"] != "Architectural Context"]
    gi = GridHash(1.0)
    for i, el in enumerate(inner):
        gi.insert(i, el["bb"])
    bvhs = {}
    seen = set()
    for i, el in enumerate(inner):
        for j in gi.query(el["bb"]):
            if j <= i or (i, j) in seen:
                continue
            seen.add((i, j))
            ot = inner[j]
            if el["links"] & ot["links"] or not aabb_hit(el["bb"], ot["bb"]):
                continue
            for k, e in ((i, el), (j, ot)):
                if k not in bvhs:
                    bvhs[k] = el_bvh(e)
            if bvhs[i].overlap(bvhs[j]):
                res["internal"].append({"a": el["id"], "a_type": el["typ"], "b": ot["id"], "b_type": ot["typ"],
                                        "level": el["level"]})
    res["stats"] = {"elements_checked": len(checked), "obstacle_objects": len(obs),
                    "obstacle_bvh_built": sum(1 for o in obs if o["bvh"]), "aabb_pairs_tested": n_pairs,
                    "internal_pairs_tested": len(seen), "seconds": round(time.time() - t0, 1)}
    return res


def add_markers(pl, clash, C, M):
    by_id = {el["id"]: el for el in pl.els}
    n = 0
    for rec in clash["existing"] + [{"element": r["a"]} for r in clash["internal"]]:
        el = by_id[rec["element"]]
        bb = el["bb"]
        g = Geo()
        d = 0.05
        g.box(bb[0] - d, bb[3] + d, bb[1] - d, bb[4] + d, bb[2] - d, bb[5] + d, "MK")
        n += 1
        ob = make_object(f"PLB_ClashMarker_{n:04d}_{el['id']}", g, M, C["MK"], {"BIM_Category": "Clash Marker"})
        ob.display_type = "WIRE"
    return n


# =============================================================================
# 11. QUANTITIES, ELEMENT RECORDS, REPORT
# =============================================================================
def quantities(pl, clash, site, meta):
    els = pl.els
    by_cat = Counter(el["cat"] for el in els)
    by_type = Counter(el["typ"] for el in els)
    by_sys = Counter(el["sys"] for el in els)
    by_level = Counter(el["level"] for el in els)
    pipe_len = defaultdict(float)
    pipe_n = Counter()
    for el in els:
        if el["typ"] == "Pipe":
            pipe_len[f"{el['sys']} DN{el['dn']}"] += el["length"]
            pipe_n[el["sys"]] += 1
    len_sys = defaultdict(float)
    for k, v in pipe_len.items():
        len_sys[k.split()[0]] += v
    fx = defaultdict(Counter)
    for el in els:
        if el["cat"] == "Plumbing Fixture" and el["typ"] != "Vanity Counter":
            fx[el["level"]][el["typ"]] += 1
    fittings = Counter(el["typ"] for el in els if el["cat"] == "Pipe Fitting")
    valves = Counter(el["typ"] for el in els if el["cat"] == "Pipe Accessory")
    supports = Counter(el["typ"] for el in els if el["cat"] == "Pipe Support")
    bwo = [{"id": el["id"], "type": el["typ"], "level": el["level"], "zone": el["side"],
            "box": [round(c, 3) for c in el["bb"]], **el["extra"]} for el in els if el["cat"].startswith("Builder")]
    used_bwo = sorted({r["bwo"] for r in clash["bwo"]})
    return OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "04 Plumbing and Drainage"), ("disclaimer", DISCLAIMER),
        ("generated", meta["generated"]), ("input", meta["input"]), ("output", meta["output"]),
        ("objects_total", len(els)),
        ("linked_instances", {"objects": len(els), "unique_meshes": meta["unique_meshes"],
                              "vertices_total": sum(len(el["geo"].v) for el in els)}),
        ("count_by_category", dict(sorted(by_cat.items()))),
        ("count_by_type", dict(sorted(by_type.items()))),
        ("count_by_system", {k: by_sys[k] for k in SYSTEMS if by_sys[k]}),
        ("count_by_level", dict(sorted(by_level.items()))),
        ("fixtures_by_level", {k: dict(sorted(v.items())) for k, v in sorted(fx.items())}),
        ("fixtures_total", dict(sorted(sum(fx.values(), Counter()).items()))),
        ("pipe_segments_by_system", dict(pipe_n)),
        ("pipe_length_m_by_system", {k: round(v, 2) for k, v in len_sys.items()}),
        ("pipe_length_m_by_system_dn", {k: round(v, 2) for k, v in sorted(pipe_len.items())}),
        ("pipe_length_note", "straight pipe segments only (bends counted as fittings)"),
        ("fittings", dict(sorted(fittings.items()))),
        ("valves_and_accessories", dict(sorted(valves.items()))),
        ("supports", dict(sorted(supports.items()))),
        ("builders_work_proposed", bwo),
        ("builders_work_summary", {"proposed_total": len(bwo), "penetrated_by_new_pipework": len(used_bwo),
                                   "status": "proposed, awaiting approval (not cut into Stage 1 objects)"}),
        ("clash_check", OrderedDict([
            ("scope", "Stage 04 geometry only: mesh intersection against active physical objects of Stages "
                      "01-03.3 and between Stage 04 systems; clearance zones not checked"),
            ("stats", clash["stats"]),
            ("hard_clashes_existing", len(clash["existing"])),
            ("hard_clashes_internal", len(clash["internal"])),
            ("penetrations_in_proposed_openings", len(clash["bwo"])),
            ("existing", clash["existing"]), ("internal", clash["internal"]),
            ("penetrations", clash["bwo"]),
        ])),
        ("reserved_zones_used", {
            "PLB-W / PLB-E shafts (Stage 1)": "water risers + soil stacks; fire-protection space kept free",
            "Stage 1 high-level PLB openings": "floor water branches (no new opening)",
            "RSV-PLB-RISER x4 (Stage 3)": "rainwater stacks DN100"}),
        ("sizing_basis", "nominal sizes for visualization; no hydraulic or drainage-capacity calculation"),
        ("stage_03_3_open_items_carried", {
            "hydraulic_trapeze_support_pairs_intersecting": 24,
            "structural_openings_awaiting_approval": 28,
            "anchor_details_awaiting_confirmation": 96}),
    ])


def element_records(pl):
    return [{"id": el["id"], "name": el["name"], "category": el["cat"], "type": el["typ"], "system": el["sys"],
             "level": el["level"], "zone": el["side"], "size": el["size"], "dn": el["dn"], "length_m": el["length"],
             "phase": el["phase"], "collection": el["collection"], "bbox": [round(c, 3) for c in el["bb"]],
             **({"path": el["path"]} if el["path"] else {})} for el in pl.els]


def report_text(Q):
    cc = Q["clash_check"]
    fx = Q["fixtures_total"]
    L = []
    w = L.append
    w("HORIZON BUSINESS CENTER - STAGE 04 - САНТЕХНІКА ТА КАНАЛІЗАЦІЯ - КОРОТКИЙ ЗВІТ")
    w("=" * 78)
    w("Концептуальна візуалізаційна модель (ШІ). Не для будівництва. Діаметри номінальні, без розрахунку.")
    w(f"Вхід: {Q['input']['file']} (md5 {Q['input']['md5']}); вихід: {Q['output']}")
    w(f"Створено: {Q['generated']}. Рендеринг не виконувався. Попередні стадії не змінювались.")
    w("")
    w("1. ЩО СТВОРЕНО (фактичні кількості з моделі)")
    w(f"   Об'єктів Stage 04: {Q['objects_total']} (колекція PLUMBING_SYSTEMS, HBC_Stage = 4); linked instances:")
    w(f"   {Q['linked_instances']['unique_meshes']} унікальних mesh на {Q['objects_total']} об'єктів "
      "(однакові прилади й поверхи ділять одну геометрію).")
    w("   Туалетні блоки біля центрального ядра на L01-L06: захід (чоловічий), схід (жіночий + доступний).")
    w("   Прилади всього: " + ", ".join(f"{k} {v}" for k, v in fx.items()) + ".")
    w("   Довжина прямих труб, м: " + ", ".join(f"{k} {v}" for k, v in Q["pipe_length_m_by_system"].items()) + ".")
    w("   Фітинги: " + ", ".join(f"{k} {v}" for k, v in Q["fittings"].items()) + ".")
    w("   Арматура: " + ", ".join(f"{k} {v}" for k, v in Q["valves_and_accessories"].items()) + ".")
    w("   Кріплення (спрощені): " + ", ".join(f"{k} {v}" for k, v in Q["supports"].items()) + ".")
    w("   Стояки в шахтах PLB-W / PLB-E: MCW DN50 (ввід до бака), DCW DN50, DHW DN40, DHWR DN20,")
    w("   каналізаційний стояк DN100 з клапаном впуску повітря. Дах біля ядра: бак, насосна станція,")
    w("   електричний накопичувальний водонагрівач з циркуляційним насосом. Дощова каналізація: 4 воронки,")
    w("   стояки DN100 у зарезервованих зонах RSV-PLB-RISER стояків на кінцях крил.")
    w("   Кольори: MCW темно-бірюзовий, DCW бірюзовий, DHW малиновий, DHWR рожевий, SAN коричневий, RW зелений.")
    w("")
    w("2. ПЕРЕВІРКА НОВОЇ ГЕОМЕТРІЇ (один прогін)")
    st = cc["stats"]
    w(f"   Перетини сіток: {st['elements_checked']} нових елементів проти {st['obstacle_objects']} фізичних об'єктів")
    w(f"   Stage 01-03.3 ({st['aabb_pairs_tested']} пар-кандидатів) і між системами Stage 04 "
      f"({st['internal_pairs_tested']} пар).")
    w(f"   Жорсткі колізії з існуючими системами: {cc['hard_clashes_existing']}.")
    w(f"   Жорсткі колізії між системами Stage 04: {cc['hard_clashes_internal']}.")
    w(f"   Проходи через запропоновані отвори (не колізії, потребують погодження): "
      f"{cc['penetrations_in_proposed_openings']}.")
    w("   Зазори (м'які колізії) не перевірялись. Огородження фасаду враховано як фізичні об'єкти.")
    w("")
    bs = Q["builders_work_summary"]
    w("3. ЗАПРОПОНОВАНІ БУДІВЕЛЬНІ РОБОТИ (не вирізано в моделі)")
    w(f"   Усього {bs['proposed_total']}; з них перетнуто новими трубами {bs['penetrated_by_new_pipework']}.")
    kinds = Counter(b["type"] for b in Q["builders_work_proposed"])
    for k, v in kinds.items():
        w(f"   - {k}: {v}")
    w("   Колекція PLB_93_BUILDERS_WORK_PROPOSED (виключена з шару перегляду).")
    w("")
    w("4. ВІДКРИТІ ПИТАННЯ")
    w("   Нові (Stage 04):")
    w(f"   - {bs['proposed_total']} запропонованих отворів чекають погодження конструктора.")
    w("   - Розміри труб номінальні; гідравлічний розрахунок і розрахунок каналізації не виконувались.")
    w("   - Підземні ділянки (ввід води, випуски каналізації та дощових стояків) - заглушки, 'by others'.")
    w("   - Перегородки кабін, двері, оздоблення туалетів не моделювались (лише прилади та панелі IPS).")
    w("   - Розміщення туалетних блоків і обладнання на даху - пропозиція, потребує погодження архітектора.")
    w("   - 4 дощові воронки на крила - показово; ухили покрівлі та кількість воронок не розраховані.")
    w("   - Простір пожежогасіння в шахтах PLB-W / PLB-E зарезервовано для Stage 05.")
    if cc["hard_clashes_existing"] or cc["hard_clashes_internal"]:
        w("   - НЕВИРІШЕНІ КОЛІЗІЇ: див. HBC_Plumbing_Quantities.json -> clash_check; маркери в PLB_94.")
    w("   Перенесено з Stage 03.3 без змін (не виправлялись):")
    oi = Q["stage_03_3_open_items_carried"]
    w(f"   - {oi['hydraulic_trapeze_support_pairs_intersecting']} пари гідравлічних трапецієвидних опор перетинаються;")
    w(f"   - {oi['structural_openings_awaiting_approval']} запропонованих отворів у конструкціях чекають погодження;")
    w(f"   - {oi['anchor_details_awaiting_confirmation']} анкерних вузлів чекають підтвердження.")
    w("   Stage 03.3 повторно не запускався. Модель не готова до будівництва.")
    return "\n".join(L) + "\n"


# =============================================================================
# 12. ROLLBACK, MAIN
# =============================================================================
def rollback():
    obs = {ob.name: ob for ob in bpy.data.objects if ob.get("HBC_Stage") == STAGE}
    root = bpy.data.collections.get(ROOT)
    if root:
        obs.update({ob.name: ob for ob in root.all_objects})
    found = bool(obs or root)
    data = [ob.data for ob in obs.values() if ob.data is not None]
    if obs:
        bpy.data.batch_remove(list(obs.values()))
    if root:
        for c in [*root.children_recursive, root]:
            bpy.data.collections.remove(c)
    for name in (TXT_Q, TXT_E, TXT_R):
        t = bpy.data.texts.get(name)
        if t:
            bpy.data.texts.remove(t)
    orphans = [d for d in data if d.users == 0]
    orphans += [m for m in bpy.data.meshes if m.users == 0 and m.name.startswith("PLB_") and m not in orphans]
    if orphans:
        bpy.data.batch_remove(orphans)
    mats = [m for m in bpy.data.materials if m.name.startswith("PLB_") and m.users == 0]
    if mats:
        bpy.data.batch_remove(mats)
    return found


def parse_args(argv):
    argv = argv[argv.index("--") + 1:] if "--" in argv else []
    a = {"out": None, "reports": None, "save": True}
    i = 0
    while i < len(argv):
        k = argv[i]
        if k == "--out":
            a["out"] = argv[i + 1]
            i += 1
        elif k == "--reports":
            a["reports"] = argv[i + 1]
            i += 1
        elif k == "--no-save":
            a["save"] = False
        i += 1
    return a


def file_md5(path):
    h = hashlib.md5()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_text_block(name, body):
    t = bpy.data.texts.get(name) or bpy.data.texts.new(name)
    t.clear()
    t.write(body)


def main():
    a = parse_args(sys.argv)
    t0 = time.time()
    src = bpy.data.filepath
    here = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or here, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    rep_dir = os.path.abspath(a["reports"] or os.path.join(here, REPORT_DIR))
    meta = {"generated": time.strftime("%Y-%m-%d %H:%M:%S"),
            "input": {"file": os.path.basename(src), "md5": file_md5(src) if src and os.path.isfile(src) else None},
            "output": os.path.basename(out)}
    if rollback():
        print("Stage 04: previous Stage 04 objects removed")
    site = Site()
    pl = build(site)
    print(f"Stage 04: {len(pl.els)} elements generated ({time.time() - t0:.1f} s)")
    M = build_materials()
    C = build_collections(site)
    meta["unique_meshes"] = materialize(pl, C, M)
    lc = find_lc(bpy.context.view_layer.layer_collection, COLL_TAIL["BWO"])
    if lc:
        lc.exclude = True
    clash = clash_check(pl)
    n_mk = add_markers(pl, clash, C, M)
    print(f"Stage 04 clash check: existing {len(clash['existing'])}, internal {len(clash['internal'])}, "
          f"in proposed openings {len(clash['bwo'])}, markers {n_mk} ({clash['stats']['seconds']} s)")
    for r in clash["existing"][:40]:
        print("  CLASH", r["element"], r["type"], "x", r["obstacle"])
    for r in clash["internal"][:40]:
        print("  INTERNAL", r["a"], r["a_type"], "x", r["b"], r["b_type"])
    Q = quantities(pl, clash, site, meta)
    E = {"project": "HORIZON BUSINESS CENTER", "stage": "04", "disclaimer": DISCLAIMER, "elements": element_records(pl)}
    rep = report_text(Q)
    qs, es = json.dumps(Q, indent=1, ensure_ascii=False), json.dumps(E, separators=(",", ":"), ensure_ascii=False)
    write_text_block(TXT_Q, qs)
    write_text_block(TXT_E, es)
    write_text_block(TXT_R, rep)
    os.makedirs(rep_dir, exist_ok=True)
    for name, body in ((TXT_Q, qs), (TXT_E, es), (TXT_R, rep)):
        with open(os.path.join(rep_dir, name), "w", encoding="utf-8", newline="\n") as fh:
            fh.write(body)
    sc = bpy.context.scene
    sc["HBC_Stage4_prev_stage"] = sc.get("HBC_Stage", 3)
    sc["HBC_Stage"] = STAGE
    if a["save"] and bpy.app.background:
        bpy.ops.wm.save_as_mainfile(filepath=out, compress=True)
        print(f"Stage 04: saved {out}")
    print(f"Stage 04: reports in {rep_dir}; total {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()
