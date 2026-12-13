"""
HORIZON BUSINESS CENTER - STAGE 09.1 - TECHNICAL 2D DRAWING FOR THE ANIMATION OPENING
=====================================================================================
AI-assisted conceptual BIM/MEP visualization. NOT construction documentation, not certified.

Builds a coordinated L03 MEP plan as flat 2D geometry inside HORIZON_BC_STAGE_07.blend (read only) and
saves HORIZON_BC_STAGE_09_1.blend:
* true orthographic plan in the plane z = FFL + 0.01 at the model's own XY coordinates, oriented like
  CAM_S7_01_PLAN_TOP_L03 - every drawn line lies exactly under its 3D element (2D-to-3D ready);
* architecture cut at FFL + 1.21 m from the actual L03 meshes, slab edge and voids from the slab mesh;
* MEP from the element paths (HYD / HVAC records on the objects, Stage 04 record paths) or from the
  objects' world bounding boxes (fittings, FP, EL); supports and hangers are not drawn;
* one mesh object per drawing layer (merged geometry, per-face reveal_t / elem_idx attributes and one
  geometry-nodes reveal modifier) - layers toggle and reveal independently in Stage 09.2;
* sheet: border, title block, graphic scale, north indicator, legend, grid with bubbles, dimension chains
  from the column and slab geometry, system tags with leaders, flow arrows from the network parent chain,
  a free zone for the Stage 09.2 counters (values from HBC_Stage8_Statistics.json, embedded).
Existing objects, meshes, materials, cameras and visibility controls are not modified; only object hide
flags change, and the controller text block HBC_Stage9_1_Drawing.py switches them back (mode MODEL_3D).

Run (Blender 5.3.1, background):
    blender -b HORIZON_BC_STAGE_07.blend -P horizon_bc_stage9_1_technical_drawing.py --
            --out <HORIZON_BC_STAGE_09_1.blend> [--reports <dir>] [--previews <dir>] [--no-save]
"""

import contextlib
import importlib
import json
import math
import os
import re
import sys
import time
from collections import Counter, OrderedDict, defaultdict

import bpy
from mathutils import Vector
from mathutils.geometry import tessellate_polygon

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
p5 = importlib.import_module("horizon_bc_stage5_fire_protection")
p4 = p5.p4

STAGE = 9.1
LEVEL, FFL = "L03", 8.4
CUT_Z, SLAB_CUT_Z = FFL + 1.2137, FFL - 0.0513
Z0 = FFL + 0.01
ROOT, CAM_COLL = "STAGE9_1_DRAWING", "S91_CAMERAS"
SRC_CAM = "CAM_S7_01_PLAN_TOP_L03"
CAM_FULL, CAM_DETAIL = "CAM_S91_DWG_FULL", "CAM_S91_DWG_DETAIL"
GN_NAME, MOD_NAME = "HBC_DWG_Reveal", "HBC_Reveal"
REPORT_DIR = "HBC_Stage9_1_Reports"
TXT_J, TXT_C = "HBC_Stage9_1_Drawing.json", "HBC_Stage9_1_Drawing.py"
TXT_I, TXT_S8 = "HBC_Stage9_1_DrawingIndex.json", "HBC_Stage8_Statistics.json"
DEFAULT_OUT = os.path.join("..", "HBC_Stage9_1_Deliverables", "HORIZON_BC_STAGE_09_1.blend")
RES = (1920, 1080)
DISCLAIMER = ("AI-assisted conceptual BIM/MEP visualization - NOT for construction and not certified. The drawing "
              "is a presentation plan generated from the visualization model.")
LAYERS = ["SHEET", "LEGEND", "GRID", "DIMENSIONS", "ARCH", "HVAC", "HEATING", "COOLING", "FCU", "COLD_WATER",
          "HOT_WATER", "RECIRCULATION", "DRAINAGE", "RAINWATER", "SANITARY", "FIRE", "ELECTRICAL", "LIGHTING",
          "ANNO_MAIN", "ANNO_DETAIL"]
MEP_LAYERS = LAYERS[5:18]
MODES = OrderedDict([("DRAWING_2D", [n for n in LAYERS if n != "ANNO_DETAIL"]),
                     ("DETAIL", [n for n in LAYERS if n not in ("ANNO_MAIN", "LEGEND")]),
                     ("ARCH_ONLY", ["SHEET", "GRID", "DIMENSIONS", "ARCH"]),
                     ("MODEL_3D", [])])
MODE_CAM = {"DRAWING_2D": CAM_FULL, "DETAIL": CAM_DETAIL, "ARCH_ONLY": CAM_FULL}
PREVIEWS = [("HBC_S91_01_full_drawing.png", "DRAWING_2D"), ("HBC_S91_02_detail_closeup.png", "DETAIL"),
            ("HBC_S91_03_architecture_only.png", "ARCH_ONLY")]

# z offsets above Z0 (m): paper < architecture < grid < MEP < symbols < masks < annotation
DZ_PAPER, DZ_FILL, DZ_GRID, DZ_ALINE = -0.004, 0.0, 0.001, 0.002
DZ_SYM, DZ_ARROW, DZ_MASK, DZ_ANNO = 0.012, 0.015, 0.018, 0.020
LDZ = {"SANITARY": 0.0035, "HVAC": 0.004, "ELECTRICAL": 0.006, "HEATING": 0.008, "COOLING": 0.0085,
       "COLD_WATER": 0.009, "HOT_WATER": 0.0092, "RECIRCULATION": 0.0094, "DRAINAGE": 0.0096, "RAINWATER": 0.0098,
       "FIRE": 0.010, "FCU": 0.0115, "LIGHTING": 0.013}
RISER_MIN = 1.2
CAPC = 0.36  # cap-height centre of the font at size 1
FONT_FILES = [os.path.join(os.environ.get("WINDIR", "C:/Windows"), "Fonts", "arial.ttf")]  # Revit-like sans
FONT_USED = ["Bfont Regular"]
MAIN_TXT, DIM_TXT, BUB_TXT, LEG_TXT, DET_TXT = 1.05, 0.95, 1.45, 1.0, 0.34
DETAIL_W, DETAIL_H = 32.0, 18.0
DIM1, DIM2, BUB_FAR, BUB_NEAR, BUB_R = 2.6, 5.0, 8.6, 4.0, 1.3
MARGIN, GAP, RIGHT_W = 3.6, 3.0, 27.5
CX = CY = 0.0  # sheet origin (world XY of the source plan camera); set in main()
NEUTRAL = {"PAPER": "#ffffff", "MASK": "#ffffff", "INK": "#262626", "INK_GREY": "#6e6e6e", "GRID": "#a9a9a9",
           "GRID_RING": "#666666", "DIM": "#4d4d4d", "COL_POCHE": "#a6a6a6", "WALL_POCHE": "#c9c9c9",
           "ARCH_LINE": "#595959", "GLASS_FILL": "#d3dde3", "GLASS_LINE": "#8696a2", "SLAB_EDGE": "#6b6b6b",
           "VOID": "#9e9e9e", "STAIR": "#8a8a8a", "TERM_FILL": "#ffffff", "FCU_LINE": "#3b3b3b",
           "FIX_LINE": "#5a5a5a", "LED_FILL": "#ffffff", "LED_LINE": "#6a6a6a", "LEADER": "#3a3a3a"}
SYSTEM_DEFAULT = {"SA": "#1f5fbf", "RA": "#4f9be6", "HWF": "#c25a0e", "HWR": "#d98a4a", "CHWF": "#552b8f",
                  "CHWR": "#7d5aa8", "DCW": "#00a7bd", "DHW": "#cc1f77", "DHWR": "#e38bb5", "SAN": "#7d5332",
                  "RW": "#2f8f3c", "SPR": "#c4141c", "ELP": "#ffc400"}
PLB_LAYER = {"DCW": "COLD_WATER", "MCW": "COLD_WATER", "DHW": "HOT_WATER", "DHWR": "RECIRCULATION",
             "SAN": "DRAINAGE", "RW": "RAINWATER", "FIX": "SANITARY"}
SYS_NAME = {"HWF": "LTHW", "HWR": "LTHW", "CHWF": "CHW", "CHWR": "CHW"}


# =============================================================================
# 1. COLOURS, SHEET COORDINATES
# =============================================================================
def srgb_lin(c):
    return tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)


def lin_srgb(c):
    return tuple(12.92 * x if x <= 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055 for x in c)


def hex_lin(h):
    h = h.lstrip("#")
    return srgb_lin(tuple(int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)))


def lin_hex(c):
    return "#" + "".join(f"{round(max(0.0, min(1.0, x)) * 255):02x}" for x in lin_srgb(c))


def tint(c, k):
    return srgb_lin(tuple(1 - k * (1 - x) for x in lin_srgb(c)))


def shade(c, k):
    return srgb_lin(tuple(x * k for x in lin_srgb(c)))


def s2w(u, v):
    """Sheet (u right, v up in the image of the plan camera) -> world XY."""
    return CX + v, CY - u


def w2s(x, y):
    return CY - y, x - CX


# =============================================================================
# 2. GEOMETRY ACCUMULATOR AND PRIMITIVES (world XY)
# =============================================================================
class Layer:
    def __init__(self, name):
        self.name, self.v, self.f, self.m, self.t, self.e, self.keys = name, [], [], [], [], [], []
        self.ext, self.k_of = {}, []

    def _mi(self, key):
        if key not in self.keys:
            self.keys.append(key)
        return self.keys.index(key)

    def _track(self, pts, e):
        if e < 0:
            return
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        b = self.ext.get(e)
        self.ext[e] = [min(xs), min(ys), max(xs), max(ys)] if b is None else \
            [min(b[0], min(xs)), min(b[1], min(ys)), max(b[2], max(xs)), max(b[3], max(ys))]

    def poly(self, pts, dz, key, t, e=-1):
        if len(pts) < 3:
            return
        i0, z = len(self.v), Z0 + dz
        self.v.extend((p[0], p[1], z) for p in pts)
        self.f.append(tuple(range(i0, i0 + len(pts))))
        self.m.append(self._mi(key))
        self.t.append(t)
        self.e.append(e)
        self.k_of.append(key)
        self._track(pts, e)

    def tris(self, pts, tris, dz, key, t, e=-1):
        if not tris:
            return
        i0, z, mi = len(self.v), Z0 + dz, self._mi(key)
        self.v.extend((p[0], p[1], z) for p in pts)
        for a, b, c in tris:
            self.f.append((i0 + a, i0 + b, i0 + c))
            self.m.append(mi)
            self.t.append(t)
            self.e.append(e)
            self.k_of.append(key)
        self._track(pts, e)


def seg_quad(a, b, hw, ext=0.0):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    if n < 1e-6:
        return None
    ux, uy = dx / n, dy / n
    nx, ny = -uy, ux
    ax, ay, bx, by = a[0] - ux * ext, a[1] - uy * ext, b[0] + ux * ext, b[1] + uy * ext
    return [(ax + nx * hw, ay + ny * hw), (bx + nx * hw, by + ny * hw), (bx - nx * hw, by - ny * hw),
            (ax - nx * hw, ay - ny * hw)]


def line(L, a, b, w, dz, key, t, e=-1, cap=True):
    q = seg_quad(a, b, w / 2, w / 2 if cap else 0.0)
    if q:
        L.poly(q, dz, key, t, e)


def closed(L, pts, w, dz, key, t, e=-1):
    for a, b in zip(pts, pts[1:] + pts[:1], strict=False):
        line(L, a, b, w, dz, key, t, e)


def dash_segs(a, b, on, off):
    n = math.dist(a, b)
    if n < 1e-6:
        return []
    ux, uy, s, out = (b[0] - a[0]) / n, (b[1] - a[1]) / n, 0.0, []
    while s < n:
        e = min(s + on, n)
        out.append(((a[0] + ux * s, a[1] + uy * s), (a[0] + ux * e, a[1] + uy * e)))
        s = e + off
    return out


def circle(c, r, n=20):
    return [(c[0] + r * math.cos(2 * math.pi * k / n), c[1] + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def ring(L, c, ro, ri, dz, key, t, e=-1, n=20):
    a, b = circle(c, ro, n), circle(c, ri, n)
    for k in range(n):
        L.poly([a[k], a[(k + 1) % n], b[(k + 1) % n], b[k]], dz, key, t, e)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def bowtie(L, c, d, size, dz, key, t, e=-1):
    ux, uy = d
    nx, ny, a, b = -uy, ux, size / 2, size * 0.36
    L.poly([c, (c[0] - ux * a + nx * b, c[1] - uy * a + ny * b), (c[0] - ux * a - nx * b, c[1] - uy * a - ny * b)],
           dz, key, t, e)
    L.poly([c, (c[0] + ux * a - nx * b, c[1] + uy * a - ny * b), (c[0] + ux * a + nx * b, c[1] + uy * a + ny * b)],
           dz, key, t, e)


def arrow(L, c, d, length, dz, key, t, e=-1):
    ux, uy = d
    nx, ny = -uy, ux
    tip = (c[0] + ux * length * 0.55, c[1] + uy * length * 0.55)
    bx, by = c[0] - ux * length * 0.45, c[1] - uy * length * 0.45
    L.poly([tip, (bx + nx * length * 0.36, by + ny * length * 0.36), (bx - nx * length * 0.36, by - ny * length * 0.36)],
           dz, key, t, e)


# sheet-space versions
def sline(L, a, b, w, dz, key, t, cap=True):
    line(L, s2w(*a), s2w(*b), w, dz, key, t, -1, cap)


def spoly(L, pts, dz, key, t):
    L.poly([s2w(*p) for p in pts], dz, key, t)


def srect_outline(L, u0, v0, u1, v1, w, dz, key, t):
    closed(L, [s2w(u0, v0), s2w(u1, v0), s2w(u1, v1), s2w(u0, v1)], w, dz, key, t)


# =============================================================================
# 3. TEXT (Blender font -> triangles, measured once, merged into the layer meshes)
# =============================================================================
class Metrics:
    """Glyph triangles + extents; sizes are normalised so that the cap height of 'H' = 0.72 x size."""

    def __init__(self, cache=None):
        self.cache, self.req, self.k, self.capc = cache, {"H"}, 1.0, CAPC
        if cache and "H" in cache:
            top = cache["H"][5]
            self.k, self.capc = 0.72 / top, top / 2

    def get(self, s):
        if self.cache is None:
            self.req.add(s)
            return [], [], 0.0, 0.6 * len(s), -0.2, 0.74
        return self.cache[s]


def measure(strings):
    coll = bpy.data.collections.new("S91_TMP_TEXT")
    bpy.context.scene.collection.children.link(coll)
    path = next((f for f in FONT_FILES if os.path.isfile(f)), None)
    font = bpy.data.fonts.load(path, check_existing=False) if path else None
    FONT_USED[0] = os.path.basename(path) if font else "Bfont Regular"
    obs = {}
    for s in sorted(strings):
        cu = bpy.data.curves.new("S91_T", "FONT")
        if font:
            cu.font = font
        cu.body, cu.size, cu.resolution_u = s, 1.0, 4
        cu.align_x, cu.align_y = "LEFT", "BOTTOM_BASELINE"
        ob = bpy.data.objects.new("S91_T", cu)
        coll.objects.link(ob)
        obs[s] = ob
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    out = {}
    for s, ob in obs.items():
        ev = ob.evaluated_get(dg)
        me = ev.to_mesh()
        me.calc_loop_triangles()
        vs = [(v.co.x, v.co.y) for v in me.vertices]
        tr = [tuple(t.vertices) for t in me.loop_triangles]
        ev.to_mesh_clear()
        if vs:
            xs, ys = [p[0] for p in vs], [p[1] for p in vs]
            out[s] = (vs, tr, min(xs), max(xs), min(ys), max(ys))
        else:
            out[s] = ([], [], 0.0, 0.3 * len(s), 0.0, 0.7)
    curves = [ob.data for ob in obs.values()]
    bpy.data.batch_remove(list(obs.values()))
    bpy.data.batch_remove(curves)
    bpy.data.collections.remove(coll)
    if font and font.users == 0:
        bpy.data.fonts.remove(font)  # glyphs are baked into the layer meshes; no font file reference is saved
    return out


def text_box(T, s, size, u, v, anchor="C", rot=0):
    _vs, _tr, x0, x1, y0, y1 = T.get(s)
    xc, size, cc = {"C": (x0 + x1) / 2, "L": x0, "R": x1}[anchor], size * T.k, T.capc
    if rot == 0:
        return u + (x0 - xc) * size, v + (y0 - cc) * size, u + (x1 - xc) * size, v + (y1 - cc) * size
    return u - (y1 - cc) * size, v + (x0 - xc) * size, u - (y0 - cc) * size, v + (x1 - xc) * size


def text(L, T, s, size, u, v, key, t, anchor="C", rot=0, dz=DZ_ANNO, mask=None):
    vs, tr, x0, x1, _y0, _y1 = T.get(s)
    xc, k = {"C": (x0 + x1) / 2, "L": x0, "R": x1}[anchor], size * T.k
    pts = []
    for x, y in vs:
        dx, dy = (x - xc) * k, (y - T.capc) * k
        du, dv = (dx, dy) if rot == 0 else (-dy, dx)
        pts.append(s2w(u + du, v + dv))
    box = text_box(T, s, size, u, v, anchor, rot)
    if mask is not None:
        spoly(L, rect(box[0] - mask, box[1] - mask, box[2] + mask, box[3] + mask), DZ_MASK, "MASK", t)
    L.tris(pts, tr, dz, key, t)
    return box


def overlap(a, b, gap=0.0):
    return a[0] < b[2] + gap and b[0] < a[2] + gap and a[1] < b[3] + gap and b[1] < a[3] + gap


def seg_cross(p, q, r, s):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2, d3, d4 = orient(r, s, p), orient(r, s, q), orient(p, q, r), orient(p, q, s)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0)


def seg_box(p, q, b):
    corners = rect(*b)
    if b[0] <= p[0] <= b[2] and b[1] <= p[1] <= b[3]:
        return True
    return any(seg_cross(p, q, c0, c1) for c0, c1 in zip(corners, corners[1:] + corners[:1], strict=False))


def nearest_on_box(b, p):
    return min(max(p[0], b[0]), b[2]), min(max(p[1], b[1]), b[3])


def place(T, s, size, target, region, placed, leaders, pad, step, near=None, avoid=()):
    """Best label box (u,v) for a target: inside region, no overlap, short leader, few crossings."""
    b0 = text_box(T, s, size, 0.0, 0.0)
    w, h = b0[2] - b0[0] + 2 * pad, b0[3] - b0[1] + 2 * pad
    u0, v0, u1, v1 = region
    if near:
        u0, v0 = max(u0, target[0] - near), max(v0, target[1] - near)
        u1, v1 = min(u1, target[0] + near), min(v1, target[1] + near)
    best, cu = None, u0 + w / 2
    while cu <= u1 - w / 2 + 1e-6:
        cv = v0 + h / 2
        while cv <= v1 - h / 2 + 1e-6:
            box = (cu - w / 2, cv - h / 2, cu + w / 2, cv + h / 2)
            a = nearest_on_box(box, target)
            score = math.dist(a, target)
            if (best is None or score < best[0]) and not any(overlap(box, b, 0.12) for b in placed):
                score += 25 * sum(seg_cross(a, target, p, q) for p, q in leaders)
                score += 25 * sum(seg_box(a, target, b) for b in placed)
                score += 10 * sum(box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3] for p in avoid if p != target)
                if best is None or score < best[0]:
                    best = (score, box, a)
            cv += step
        cu += step
    if best is None:
        return None
    _score, box, a = best
    cu, cv = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    c0 = text_box(T, s, size, cu, cv)
    dv = cv - (c0[1] + c0[3]) / 2
    return box, (cu, cv + dv), a


# =============================================================================
# 4. MODEL DATA (L03 elements, architecture cut, grid)
# =============================================================================
def bbw(ob):
    mw = p5.world_matrix(ob)
    pts = [mw @ Vector(c) for c in ob.bound_box]
    return (min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts),
            max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts))


def mat_colour(ob):
    m = ob.active_material
    if m is None:
        return None
    if m.node_tree:
        for n in m.node_tree.nodes:
            if n.type == "BSDF_PRINCIPLED":
                return tuple(n.inputs["Base Color"].default_value[:3]), m.name
    return tuple(m.diffuse_color[:3]), m.name


def jpath(v):
    if not v:
        return None
    p = json.loads(v) if isinstance(v, str) else v
    return [tuple(map(float, q)) for q in p] if p else None


def scan(plb_paths):
    els, colours = [], {}
    for ob in bpy.data.objects:
        g = ob.get("HBC_VIS_GROUP", "")
        if not g.startswith("MEP_") or ob.get("HBC_VIS_LEVEL") != LEVEL:
            continue
        if g == "MEP_HYDRONIC":
            e = {"id": ob.get("HYD_id"), "cls": ob.get("HYD_class"), "typ": ob.get("HYD_type"),
                 "sys": ob.get("HYD_system"), "size": str(ob.get("HYD_size") or ""), "path": jpath(ob.get("HYD_Path")),
                 "t": ob.get("HYD_draw_t"), "parent": ob.get("HYD_parent")}
        elif g == "MEP_HVAC":
            e = {"id": ob.get("HVAC_id"), "cls": ob.get("HVAC_class"), "typ": ob.get("HVAC_type"),
                 "sys": ob.get("HVAC_system"), "size": str(ob.get("HVAC_size") or ""),
                 "path": jpath(ob.get("HVAC_Path")), "t": ob.get("HVAC_draw_t"), "parent": ob.get("HVAC_parent")}
        else:
            i = ob.get("BIM_ID")
            e = {"id": i, "cls": ob.get("BIM_Category"), "typ": ob.get("BIM_Type"), "sys": ob.get("BIM_System"),
                 "size": str(ob.get("BIM_Size") or ""), "path": jpath(plb_paths.get(i)), "t": None, "parent": None,
                 "dn": ob.get("BIM_DN")}
        cls = e["cls"] or ""
        if "Support" in cls or cls in ("Architectural Context",):
            continue
        e["g"], e["ob"], e["bb"] = g, ob.name, bbw(ob)
        k = ckey(e)
        if cls in ("Pipe", "Duct", "Cable Tray") and k and k not in colours:
            mc = mat_colour(ob)
            if mc:
                colours[k] = mc
        els.append(e)
    return els, colours


def ckey(e):
    s = e["sys"]
    if e["g"] == "MEP_HVAC":
        return "SA" if s == "Supply Air" else "RA" if s == "Return Air" else None
    if e["g"] == "MEP_FIRE":
        return "SPR"
    if e["g"] == "MEP_ELECTRICAL":
        return "ELP"
    return "DCW" if s == "MCW" else s


def layer_of(e):
    g, s, c = e["g"], e["sys"], e["cls"]
    if g == "MEP_HVAC":
        return "HVAC"
    if g == "MEP_HYDRONIC":
        if c == "Mechanical Equipment":
            return "FCU"
        return "HEATING" if s in ("HWF", "HWR") else "COOLING" if s in ("CHWF", "CHWR") else None
    if g == "MEP_PLUMBING":
        return PLB_LAYER.get(s)
    if g == "MEP_FIRE":
        return "FIRE"
    return "LIGHTING" if c == "Lighting Fixture" else "ELECTRICAL"


def dn_of(e):
    if e.get("dn"):
        return int(e["dn"])
    m = re.search(r"DN(\d+)", e["size"])
    return int(m.group(1)) if m else None


def duct_w(size):
    s = size.split("/")[0]
    ws = [int(a) / 1000 for a, _b in re.findall(r"(\d+)x(\d+)", s)]
    if ws:
        return ws[0], (ws[1] if len(ws) > 1 and ">" in s else ws[0])
    d = re.findall(r"D(\d+)", s)
    v = int(d[0]) / 1000 if d else 0.25
    return v, v


def pipe_w(dn):
    if not dn:
        return 0.08
    return 0.13 if dn >= 100 else 0.115 if dn >= 65 else 0.095 if dn >= 40 else 0.075


def hsegs(e):
    """Horizontal plan segments of an element (path or bounding-box centreline)."""
    if e["path"]:
        p = e["path"]
        return [((a[0], a[1]), (b[0], b[1])) for a, b in zip(p, p[1:], strict=False)
                if math.hypot(b[0] - a[0], b[1] - a[1]) >= 0.02]
    kind, data, _w = bb_line(e["bb"])
    return [tuple(data)] if kind == "line" else []


def bb_line(bb):
    x0, y0, z0, x1, y1, z1 = bb
    dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
    if max(dx, dy) < 0.6 and dz > RISER_MIN:
        return "riser", ((x0 + x1) / 2, (y0 + y1) / 2), max(dx, dy)
    if dx >= dy:
        return "line", [(x0, (y0 + y1) / 2), (x1, (y0 + y1) / 2)], dy
    return "line", [((x0 + x1) / 2, y0), ((x0 + x1) / 2, y1)], dx


def bbc(e):
    b = e["bb"]
    return (b[0] + b[3]) / 2, (b[1] + b[4]) / 2


def hlen(e):
    return sum(math.dist(a, b) for a, b in hsegs(e))


def mid_dir(e):
    s = max(hsegs(e), key=lambda ab: math.dist(*ab), default=None)
    if not s:
        return bbc(e), (1.0, 0.0)
    (a, b), n = s, math.dist(*s)
    return ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), ((b[0] - a[0]) / n, (b[1] - a[1]) / n)


def wing_of(e, dd):
    x = bbc(e)[0]
    fr = dd["footprint_grid_rects"]
    return "W" if x < fr["west_wing"][1] else "E" if x > fr["east_wing"][0] else "C"


def section_loops(ob, z):
    return chain(section_segs(ob, z))


def section_segs(ob, z):
    vs, tris = p5.mesh_world(ob)
    segs = []
    for tri in tris:
        P, pts = [vs[i] for i in tri], []
        for p, q in ((P[0], P[1]), (P[1], P[2]), (P[2], P[0])):
            dp, dq = p.z - z, q.z - z
            if (dp < 0) != (dq < 0):
                k = dp / (dp - dq)
                pts.append((p.x + (q.x - p.x) * k, p.y + (q.y - p.y) * k))
        if len(pts) == 2:
            segs.append(pts)
    return segs


def pip(p, lp):
    x, y, c = p[0], p[1], False
    for (x0, y0), (x1, y1) in zip(lp, lp[1:] + lp[:1], strict=False):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            c = not c
    return c


def nest_groups(lps):
    """[(outer loop, [hole loops])] by even/odd nesting depth."""
    depth = [sum(pip(lp[0], o) for o in lps if o is not lp) for lp in lps]
    return [(lp, [h for j, h in enumerate(lps) if depth[j] == depth[k] + 1 and pip(h[0], lp)])
            for k, lp in enumerate(lps) if depth[k] % 2 == 0]


def chain(segs, nd=4):
    def key(p):
        return round(p[0], nd), round(p[1], nd)
    adj = defaultdict(list)
    for i, (a, b) in enumerate(segs):
        adj[key(a)].append((i, b))
        adj[key(b)].append((i, a))
    used, loops = [False] * len(segs), []
    for i, (a, b) in enumerate(segs):
        if used[i]:
            continue
        used[i], loop, start, cur = True, [a, b], key(a), key(b)
        while cur != start:
            nxt = next(((j, p) for j, p in adj[cur] if not used[j]), None)
            if nxt is None:
                break
            used[nxt[0]] = True
            loop.append(nxt[1])
            cur = key(nxt[1])
        if cur == start and len(loop) >= 4:
            lp = simplify(loop[:-1])
            if len(lp) >= 3:
                loops.append(lp)
    return loops


def simplify(lp):
    out = []
    for p in lp:
        if not out or math.dist(out[-1], p) > 1e-4:
            out.append(p)
    changed = True
    while changed and len(out) > 3:
        changed = False
        for k in range(len(out)):
            a, b, c = out[k - 1], out[k], out[(k + 1) % len(out)]
            if abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) < 1e-6:
                out.pop(k)
                changed = True
                break
    return out


def area(lp):
    return 0.5 * sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(lp, lp[1:] + lp[:1], strict=False))


def centroid(lp):
    return sum(p[0] for p in lp) / len(lp), sum(p[1] for p in lp) / len(lp)


def inside(p, b, m=0.0):
    return b[0] - m <= p[0] <= b[1] + m and b[2] - m <= p[1] <= b[3] + m


def architecture(dd):
    A = {"cuts": [], "slab_outer": [], "holes": [], "filled": [], "lobby_holes": [], "columns": [], "glass": []}
    for ob in bpy.data.objects:
        if ob.get("HBC_VIS_LEVEL") != LEVEL or ob.type != "MESH":
            continue
        g = ob.get("HBC_VIS_GROUP", "")
        if g == "ARCH_FACADE":
            A["glass"].extend(section_segs(ob, CUT_Z))
        elif g in ("ARCH_COLUMNS", "ARCH_CORES"):
            lps = section_loops(ob, CUT_Z)
            if lps:
                A["cuts"].append((g, ob.name, lps))
            if g == "ARCH_COLUMNS":
                b = bbw(ob)
                A["columns"].append(((b[0] + b[3]) / 2, (b[1] + b[4]) / 2))
        elif g == "ARCH_SLABS":
            grp = nest_groups(section_loops(ob, SLAB_CUT_Z))
            if ob.name == f"{LEVEL}_SLAB":
                A["slab_outer"] = [o for o, _h in grp]
                A["holes"] = [h for _o, hs in grp for h in hs]
            else:
                A["filled"].extend(o for o, _h in grp)
                A["lobby_holes"].extend(h for _o, hs in grp for h in hs)
    if not A["slab_outer"]:
        raise RuntimeError(f"{LEVEL}_SLAB section not found")
    core = dd["core"]
    ox, oy = core["inner_origin"]
    zones = {k: [ox + v[0], ox + v[1], oy + v[2], oy + v[3]] for k, v in core["zones_local_uv"].items()}
    A["lifts"] = {lf["id"]: lf["bbox_xy"] for lf in dd["lifts"]}
    A["stairs"] = {k: zones[k] for k in ("S1", "S2") if k in zones}
    A["stairs"].update({wc["stair"]: wc["stair_bbox"] for wc in dd["wing_cores"]})
    A["shafts"] = {s["id"]: s["bbox_xy"] for s in dd["shafts"]}
    A["shafts"].update({wc["riser"]: wc["riser_bbox"] for wc in dd["wing_cores"]})
    A["zones"] = zones
    # grid: columns cross-checked against the design grid
    gx = {k: float(v) for k, v in dd["grid"]["x"].items()}
    gy = {k: float(v) for k, v in dd["grid"]["y"].items()}
    cxs = sorted({round(c[0], 2) for c in A["columns"]})
    cys = sorted({round(c[1], 2) for c in A["columns"]})
    A["grid_x"] = OrderedDict(sorted(gx.items(), key=lambda kv: kv[1]))
    A["grid_y"] = OrderedDict(sorted(gy.items(), key=lambda kv: kv[1]))
    A["grid_check"] = {"column_centres_x": cxs, "column_centres_y": cys,
                       "grid_lines_with_l03_columns": sorted(k for k, v in {**gx, **gy}.items()
                                                             if any(abs(v - c) < 0.02 for c in cxs + cys)),
                       "every_column_on_grid": all(any(abs(c - v) < 0.02 for v in gx.values()) for c in cxs)
                       and all(any(abs(c - v) < 0.02 for v in gy.values()) for c in cys)}
    return A


# =============================================================================
# 5. DRAWING BUILDERS
# =============================================================================
def sheet_layout(A):
    allp = [w2s(*p) for lp in A["slab_outer"] + A["filled"] for p in lp]
    us, vs = [p[0] for p in allp], [p[1] for p in allp]
    P = {"pu0": min(us), "pu1": max(us), "pv0": min(vs), "pv1": max(vs)}
    zu0, zu1 = P["pu0"] - BUB_FAR - BUB_R, P["pu1"] + BUB_NEAR + BUB_R
    zv0, zv1 = P["pv0"] - BUB_NEAR - BUB_R, P["pv1"] + BUB_FAR + BUB_R
    H = zv1 - zv0 + 2 * MARGIN
    W = H * RES[0] / RES[1]
    left_w = W - (zu1 - zu0) - 2 * MARGIN - 2 * GAP - RIGHT_W
    fu0 = zu0 - GAP - left_w - MARGIN
    P.update({"zone": (zu0, zv0, zu1, zv1), "frame": (fu0, zv0 - MARGIN, fu0 + W, zv1 + MARGIN), "W": W, "H": H,
              "right": (zu1 + GAP, zv0, zu1 + GAP + RIGHT_W, zv1), "counters": (fu0 + MARGIN, zv0, zu0 - GAP, zv1),
              "px": W / RES[0]})
    return P


def build(T, els, A, C, dd, P):
    D = {n: Layer(n) for n in LAYERS}
    info = {"labels_main": [], "labels_detail": [], "arrows": [], "boxes_main": [], "boxes_detail": []}
    draw_sheet(D, T, P, info, dd)
    draw_legend(D, T, P, C, info)
    draw_grid_dims(D, T, A, P, info)
    draw_arch(D, A, P)
    idx, byid = [], {e["id"]: e for e in els}
    core_c = ((A["zones"]["LOBBY"][0] + A["zones"]["LOBBY"][1]) / 2, (A["zones"]["LOBBY"][2] + A["zones"]["LOBBY"][3]) / 2)
    for e in els:
        ln = layer_of(e)
        if ln is None:
            continue
        if e["t"] is None:
            e["t"] = math.dist(bbc(e), core_c)
        e["i"] = len(idx)
        if draw_element(D[ln], e, e["i"]):
            idx.append({"id": e["id"], "object": e["ob"], "layer": ln})
        else:
            e.pop("i")
    draw_arrows(D, els, byid, dd, info)
    win = detail_window(els, P)
    info["detail_window"] = win
    tags_main(D, T, els, A, dd, P, info)
    tags_detail(D, T, els, A, win, info)
    return D, idx, info


def draw_sheet(D, T, P, info, dd):
    L, (fu0, fv0, fu1, fv1) = D["SHEET"], P["frame"]
    spoly(L, rect(fu0 - 20, fv0 - 20, fu1 + 20, fv1 + 20), DZ_PAPER, "PAPER", 0.0)
    srect_outline(L, fu0 + 1.6, fv0 + 1.6, fu1 - 1.6, fv1 - 1.6, 0.18, DZ_ANNO, "INK", 0.05)
    ru0, rv0, ru1, rv1 = P["right"]
    tops = [("LEVEL 03", 2.5, rv1 - 1.8), ("COORDINATED MEP PLAN", 1.25, rv1 - 4.6),
            (f"FFL +{FFL:.3f}   |   PLAN CUT +{CUT_Z:.3f}", 0.8, rv1 - 6.5)]
    for k, (s, size, v) in enumerate(tops):
        info["boxes_main"].append(text(L, T, s, size, ru0, v, "INK", 0.1 + 0.02 * k, "L"))
    sline(L, (ru0, rv1 - 8.0), (ru1, rv1 - 8.0), 0.08, DZ_ANNO, "INK", 0.16)
    # north indicator (project north = +Y of the model)
    nc = (ru1 - 2.4, rv1 - 3.4)
    ring(L, s2w(*nc), 2.0, 1.9, DZ_ANNO, "INK", 0.2)
    dn = w2s(CX, CY + 1.0)
    du, dv = dn[0] - w2s(CX, CY)[0], dn[1] - w2s(CX, CY)[1]
    tip = (nc[0] + du * 1.75, nc[1] + dv * 1.75)
    side = (-dv, du)
    base = (nc[0] - du * 1.2, nc[1] - dv * 1.2)
    spoly(L, [tip, (base[0] + side[0] * 0.75, base[1] + side[1] * 0.75), nc], DZ_ANNO, "INK", 0.2)
    spoly(L, [tip, nc, (base[0] - side[0] * 0.75, base[1] - side[1] * 0.75)], DZ_ANNO + 0.0005, "INK_GREY", 0.2)
    info["boxes_main"].append(text(L, T, "N", 1.0, tip[0] + du * 1.0, tip[1] + dv * 1.0, "INK", 0.21))
    # title block
    tb_top = rv0 + 22.5
    srect_outline(L, ru0, rv0, ru1, tb_top, 0.07, DZ_ANNO, "INK", 0.6)
    for v in (tb_top - 5.2, tb_top - 8.8, tb_top - 12.0, tb_top - 15.2, tb_top - 18.8):
        sline(L, (ru0, v), (ru1, v), 0.05, DZ_ANNO, "INK", 0.6)
    um = (ru0 + ru1) / 2
    sline(L, (um, tb_top - 8.8), (um, tb_top - 15.2), 0.05, DZ_ANNO, "INK", 0.6)
    floors = len([lv for lv in dd["levels"] if lv.get("occupied")])
    rows = [("HORIZON BUSINESS CENTER", 1.35, ru0 + 1.0, tb_top - 2.0, "INK"),
            (f"OFFICE BUILDING  -  {floors} FLOORS  -  BIM/MEP CONCEPT", 0.72, ru0 + 1.0, tb_top - 4.0, "INK_GREY"),
            ("LEVEL 03  -  COORDINATED MEP PLAN", 1.0, ru0 + 1.0, tb_top - 7.0, "INK")]
    cells = [("DRAWING NO.", "HBC-M-L03-101", ru0, tb_top - 8.8), ("REVISION", "P1  -  CONCEPT", um, tb_top - 8.8),
             ("DATE", time.strftime("%Y-%m-%d"), ru0, tb_top - 12.0), ("SOURCE", "STAGE 07 MODEL", um, tb_top - 12.0)]
    for cap, val, u, v in cells:
        rows.append((cap, 0.62, u + 0.7, v - 0.9, "INK_GREY"))
        rows.append((val, 0.85, u + 0.7, v - 2.25, "INK"))
    rows += [("NOT FOR CONSTRUCTION", 0.9, ru0 + 1.0, tb_top - 20.1, "INK"),
             ("AI-ASSISTED CONCEPTUAL VISUALIZATION", 0.62, ru0 + 1.0, tb_top - 21.5, "INK_GREY"),
             ("SCALE: GRAPHIC", 0.62, ru1 - 0.8, tb_top - 17.7, "INK_GREY")]
    for k, (s, size, u, v, key) in enumerate(rows):
        anchor = "R" if s.startswith("SCALE") else "L"
        info["boxes_main"].append(text(L, T, s, size, u, v, key, 0.62 + 0.01 * k, anchor))
    # graphic scale 0-5-10-20 m (true length in model metres)
    su, sv = ru0 + 1.0, tb_top - 17.9
    for k, (a, b) in enumerate(((0, 5), (5, 10), (10, 20))):
        spoly(L, rect(su + a, sv, su + b, sv + 0.42), DZ_ANNO, "INK" if k % 2 == 0 else "PAPER", 0.8)
    srect_outline(L, su, sv, su + 20, sv + 0.42, 0.04, DZ_ANNO + 0.0005, "INK", 0.8)
    for k, val in enumerate((0, 5, 10, 20)):
        info["boxes_main"].append(text(L, T, f"{val} m" if val == 20 else str(val), 0.6, su + val, sv + 1.05, "INK",
                                       0.81 + 0.01 * k))


def legend_rows(C):
    return [("duct", "SA", "Supply air ductwork"), ("duct", "RA", "Return air ductwork"),
            ("terminal", "SA", "Diffuser / VAV box"), ("pair", ("HWF", "HWR"), "LTHW heating flow / return"),
            ("pair", ("CHWF", "CHWR"), "Chilled water flow / return"), ("fcu", None, "Fan coil unit (4-pipe)"),
            ("line", "DCW", "Domestic cold water"), ("line", "DHW", "Domestic hot water"),
            ("line", "DHWR", "Hot water recirculation"), ("line", "SAN", "Soil and waste drainage"),
            ("line", "RW", "Rainwater"), ("spr", "SPR", "Sprinkler pipework / head"),
            ("tray", "ELP", "Cable tray 300 x 100"), ("led", None, "LED luminaire 1200"),
            ("riser", None, "Riser"), ("valve", None, "Valve"), ("arrow", None, "Flow direction"),
            ("poche", None, "Structure (cut)"), ("grid", None, "Structural grid")]


def draw_legend(D, T, P, C, info):
    L, (ru0, _rv0, ru1, rv1) = D["LEGEND"], P["right"]
    info["boxes_main"].append(text(L, T, "SYSTEM LEGEND", LEG_TXT, ru0, rv1 - 9.6, "INK", 0.0, "L"))
    sline(L, (ru0, rv1 - 10.5), (ru1, rv1 - 10.5), 0.05, DZ_ANNO, "INK", 0.0)
    for k, (kind, key, label) in enumerate(legend_rows(C)):
        v, t = rv1 - 12.0 - 2.05 * k, (k + 1) / 20
        a, b, m = (ru0, v), (ru0 + 4.2, v), (ru0 + 2.1, v)
        if kind == "duct":
            spoly(L, rect(ru0, v - 0.4, ru0 + 4.2, v + 0.4), DZ_ANNO, key + "_FILL", t)
            srect_outline(L, ru0, v - 0.4, ru0 + 4.2, v + 0.4, 0.05, DZ_ANNO + 0.0005, key, t)
        elif kind == "terminal":
            spoly(L, rect(ru0 + 0.2, v - 0.5, ru0 + 1.2, v + 0.5), DZ_ANNO, "TERM_FILL", t)
            srect_outline(L, ru0 + 0.2, v - 0.5, ru0 + 1.2, v + 0.5, 0.05, DZ_ANNO + 0.0005, key, t)
            sline(L, (ru0 + 0.2, v - 0.5), (ru0 + 1.2, v + 0.5), 0.03, DZ_ANNO + 0.0005, key, t)
            sline(L, (ru0 + 0.2, v + 0.5), (ru0 + 1.2, v - 0.5), 0.03, DZ_ANNO + 0.0005, key, t)
            spoly(L, rect(ru0 + 2.0, v - 0.45, ru0 + 4.2, v + 0.45), DZ_ANNO, "TERM_FILL", t)
            srect_outline(L, ru0 + 2.0, v - 0.45, ru0 + 4.2, v + 0.45, 0.05, DZ_ANNO + 0.0005, key, t)
            sline(L, (ru0 + 2.0, v - 0.45), (ru0 + 4.2, v + 0.45), 0.03, DZ_ANNO + 0.0005, key, t)
        elif kind == "pair":
            sline(L, (ru0, v + 0.28), (ru0 + 4.2, v + 0.28), 0.12, DZ_ANNO, key[0], t)
            for p, q in dash_segs((ru0, v - 0.28), (ru0 + 4.2, v - 0.28), 0.6, 0.3):
                sline(L, p, q, 0.12, DZ_ANNO, key[1], t)
        elif kind == "fcu":
            spoly(L, rect(ru0 + 0.6, v - 0.5, ru0 + 3.6, v + 0.5), DZ_ANNO, "TERM_FILL", t)
            srect_outline(L, ru0 + 0.6, v - 0.5, ru0 + 3.6, v + 0.5, 0.05, DZ_ANNO + 0.0005, "FCU_LINE", t)
            sline(L, (ru0 + 0.6, v - 0.5), (ru0 + 3.6, v + 0.5), 0.03, DZ_ANNO + 0.0005, "FCU_LINE", t)
        elif kind == "line":
            sline(L, a, b, 0.12, DZ_ANNO, key, t)
        elif kind == "spr":
            sline(L, a, (ru0 + 2.6, v), 0.12, DZ_ANNO, key, t)
            ring(L, s2w(ru0 + 3.55, v), 0.34, 0.2, DZ_ANNO, key, t)
        elif kind == "tray":
            spoly(L, rect(ru0, v - 0.25, ru0 + 4.2, v + 0.25), DZ_ANNO, key, t)
            srect_outline(L, ru0, v - 0.25, ru0 + 4.2, v + 0.25, 0.04, DZ_ANNO + 0.0005, "ELP_LINE", t)
        elif kind == "led":
            spoly(L, rect(ru0 + 0.6, v - 0.22, ru0 + 3.6, v + 0.22), DZ_ANNO, "LED_FILL", t)
            srect_outline(L, ru0 + 0.6, v - 0.22, ru0 + 3.6, v + 0.22, 0.05, DZ_ANNO + 0.0005, "LED_LINE", t)
        elif kind == "riser":
            ring(L, s2w(*m), 0.45, 0.33, DZ_ANNO, "INK", t)
        elif kind == "valve":
            sline(L, a, b, 0.08, DZ_ANNO, "INK", t)
            bowtie(L, s2w(*m), (0.0, -1.0), 0.9, DZ_ANNO + 0.0005, "INK", t)
        elif kind == "arrow":
            sline(L, a, b, 0.08, DZ_ANNO, "INK", t)
            arrow(L, s2w(*m), (0.0, -1.0), 1.0, DZ_ANNO + 0.0005, "INK", t)
        elif kind == "poche":
            spoly(L, rect(ru0 + 1.6, v - 0.5, ru0 + 2.6, v + 0.5), DZ_ANNO, "COL_POCHE", t)
            srect_outline(L, ru0 + 1.6, v - 0.5, ru0 + 2.6, v + 0.5, 0.05, DZ_ANNO + 0.0005, "ARCH_LINE", t)
        elif kind == "grid":
            for p, q in dash_segs(a, b, 1.6, 0.3):
                sline(L, p, q, 0.05, DZ_ANNO, "GRID", t)
        info["boxes_main"].append(text(L, T, label, LEG_TXT, ru0 + 5.4, v, "INK", t, "L"))


def draw_grid_dims(D, T, A, P, info):
    G, M = D["GRID"], D["DIMENSIONS"]
    pu0, pu1, pv0, pv1 = P["pu0"], P["pu1"], P["pv0"], P["pv1"]
    nums = [(k, x - CX) for k, x in A["grid_x"].items()]          # numbered grids: horizontal lines (v)
    lets = [(k, CY - y) for k, y in A["grid_y"].items()]          # lettered grids: vertical lines (u)
    t = 0
    for k, v in nums:
        a, b = (pu0 - BUB_FAR + BUB_R, v), (pu1 + BUB_NEAR - BUB_R, v)
        for p, q in dash_segs(a, b, 2.4, 0.35):
            sline(G, p, q, 0.035, DZ_GRID, "GRID", t)
        for u in (pu0 - BUB_FAR, pu1 + BUB_NEAR):
            bubble(G, T, k, u, v, t, info)
        t += 1
    for k, u in lets:
        a, b = (u, pv0 - BUB_NEAR + BUB_R), (u, pv1 + BUB_FAR - BUB_R)
        for p, q in dash_segs(a, b, 2.4, 0.35):
            sline(G, p, q, 0.035, DZ_GRID, "GRID", t)
        for v in (pv0 - BUB_NEAR, pv1 + BUB_FAR):
            bubble(G, T, k, u, v, t, info)
        t += 1
    # dimension chains (values from column centres and the slab edge)
    us = sorted(u for _k, u in lets)
    vs = sorted(v for _k, v in nums)
    chains = [("h", pv1 + DIM1, us, False), ("h", pv1 + DIM2, [pu0, pu1], True),
              ("v", pu0 - DIM1, vs, False), ("v", pu0 - DIM2, [pv0, pv1], True)]
    dims = []
    for n, (o, c, pos, ext) in enumerate(chains):
        if o == "h":
            sline(M, (pos[0], c), (pos[-1], c), 0.03, DZ_ANNO, "DIM", n)
        else:
            sline(M, (c, pos[0]), (c, pos[-1]), 0.03, DZ_ANNO, "DIM", n)
        for p in pos:
            q = (p, c) if o == "h" else (c, p)
            sline(M, (q[0] - 0.4, q[1] - 0.4), (q[0] + 0.4, q[1] + 0.4), 0.07, DZ_ANNO, "DIM", n)
            if ext:
                e0 = (p, pv1 + 0.5) if o == "h" else (pu0 - 0.5, p)
                e1 = (p, c + 0.5) if o == "h" else (c - 0.5, p)
                sline(M, e0, e1, 0.025, DZ_ANNO, "DIM", n)
        for a, b in zip(pos, pos[1:], strict=False):
            mm = round(abs(b - a) * 1000)
            dims.append(mm)
            if o == "h":
                info["boxes_main"].append(text(M, T, str(mm), DIM_TXT, (a + b) / 2, c + 0.75, "DIM", n + 0.5))
            else:
                info["boxes_main"].append(text(M, T, str(mm), DIM_TXT, c - 0.75, (a + b) / 2, "DIM", n + 0.5,
                                               rot=90))
    info["dimensions_mm"] = dims


def bubble(G, T, label, u, v, t, info):
    G.poly(circle(s2w(u, v), BUB_R, 28), DZ_MASK, "MASK", t)
    ring(G, s2w(u, v), BUB_R, BUB_R - 0.08, DZ_ANNO, "GRID_RING", t, -1, 28)
    text(G, T, label, BUB_TXT, u, v, "INK", t)
    info["boxes_main"].append((u - BUB_R, v - BUB_R, u + BUB_R, v + BUB_R))


def draw_arch(D, A, P):
    L = D["ARCH"]
    span = P["pu1"] - P["pu0"]

    def tt(pts):
        return (w2s(*centroid(pts))[0] - P["pu0"]) / span

    style = {"ARCH_COLUMNS": ("COL_POCHE", "ARCH_LINE", 0.05, 0.0004), "ARCH_CORES": ("WALL_POCHE", "ARCH_LINE", 0.05, 0.0)}
    A["fill_skipped"] = 0
    for g, _name, lps in A["cuts"]:
        fill, ln, w, dzf = style[g]
        t = tt([p for lp in lps for p in lp])
        for outer, holes in nest_groups(lps):
            pts = [p for lp in [outer, *holes] for p in lp]
            try:
                tris = tessellate_polygon([[Vector((x, y, 0.0)) for x, y in lp] for lp in [outer, *holes]])
            except (ValueError, RuntimeError):
                tris = []
            want = abs(area(outer)) - sum(abs(area(h)) for h in holes)
            got = sum(abs(area([pts[a], pts[b], pts[c]])) for a, b, c in tris)
            if tris and abs(got - want) <= 0.02 * max(want, 1e-3):
                L.tris(pts, [tuple(tr) for tr in tris], DZ_FILL + dzf, fill, t)
            else:
                A["fill_skipped"] += 1
        for lp in lps:
            closed(L, lp, w, DZ_ALINE, ln, t)
    for a, b in A["glass"]:
        line(L, a, b, 0.035, DZ_ALINE, "GLASS_LINE", tt([a, b]))
    for lp in A["slab_outer"]:
        closed(L, lp, 0.06, DZ_ALINE, "SLAB_EDGE", 0.0)
    for lp in A["filled"]:
        closed(L, lp, 0.035, DZ_ALINE, "SLAB_EDGE", tt(lp))
    A["hole_kinds"], lifts_drawn, stairs_drawn = Counter(), set(), set()
    for lp in A["holes"] + A["lobby_holes"]:
        c, t = centroid(lp), tt(lp)
        if lp in A["holes"] and any(pip(c, f) for f in A["filled"]):
            A["hole_kinds"]["filled_by_lobby_slab"] += 1
            continue
        xs, ys = [p[0] for p in lp], [p[1] for p in lp]
        b = (min(xs), max(xs), min(ys), max(ys))
        closed(L, lp, 0.04, DZ_ALINE, "ARCH_LINE", t)
        lid = next((k for k, lb in A["lifts"].items() if inside(c, lb)), None)
        if lid:
            A["hole_kinds"]["lift"] += 1
            lifts_drawn.add(lid)
            lift_symbol(L, b, t)
        elif any(inside(c, sb) for sb in A["stairs"].values()):
            A["hole_kinds"]["stair"] += 1
            stairs_drawn.update(k for k, sb in A["stairs"].items() if inside(c, sb))
            stair(L, b, t)
        else:
            A["hole_kinds"]["shaft_void"] += 1
            line(L, (b[0], b[2]), (b[1], b[3]), 0.025, DZ_ALINE, "VOID", t)
            line(L, (b[0], b[3]), (b[1], b[2]), 0.025, DZ_ALINE, "VOID", t)
    for k, lb in A["lifts"].items():
        if k not in lifts_drawn:
            A["hole_kinds"]["lift_from_design_data"] += 1
            lift_symbol(L, lb, tt([(lb[0], lb[2]), (lb[1], lb[3])]))
    for k, sb in A["stairs"].items():
        if k not in stairs_drawn:
            A["hole_kinds"]["stair_from_design_data"] += 1
            stair(L, sb, tt([(sb[0], sb[2]), (sb[1], sb[3])]))


def lift_symbol(L, b, t, i=0.22):
    closed(L, rect(b[0] + i, b[2] + i, b[1] - i, b[3] - i), 0.03, DZ_ALINE, "VOID", t)
    line(L, (b[0] + i, b[2] + i), (b[1] - i, b[3] - i), 0.025, DZ_ALINE, "VOID", t)
    line(L, (b[0] + i, b[3] - i), (b[1] - i, b[2] + i), 0.025, DZ_ALINE, "VOID", t)


def stair(L, b, t):
    x0, x1, y0, y1 = b
    along_x = (x1 - x0) >= (y1 - y0)
    length = x1 - x0 if along_x else y1 - y0
    land = min(1.4, length * 0.22)
    mid = (y0 + y1) / 2 if along_x else (x0 + x1) / 2
    if along_x:
        line(L, (x0 + land, mid), (x1 - land, mid), 0.03, DZ_ALINE, "STAIR", t)
    else:
        line(L, (mid, y0 + land), (mid, y1 - land), 0.03, DZ_ALINE, "STAIR", t)
    s = land
    while s <= length - land + 1e-6:
        if along_x:
            line(L, (x0 + s, y0 + 0.1), (x0 + s, y1 - 0.1), 0.022, DZ_ALINE, "STAIR", t)
        else:
            line(L, (x0 + 0.1, y0 + s), (x1 - 0.1, y0 + s), 0.022, DZ_ALINE, "STAIR", t)
        s += 0.28


def draw_element(L, e, i):
    g, cls, typ, t = e["g"], e["cls"] or "", e["typ"] or "", e["t"]
    dz, k = LDZ[L.name], ckey(e)
    if g == "MEP_HVAC":
        return draw_hvac(L, e, i, k, dz, t)
    if cls == "Mechanical Equipment" and g == "MEP_HYDRONIC":
        b = e["bb"]
        L.poly(rect(b[0], b[1], b[3], b[4]), dz, "TERM_FILL", t, i)
        closed(L, rect(b[0], b[1], b[3], b[4]), 0.04, dz + 0.0005, "FCU_LINE", t, i)
        line(L, (b[0], b[1]), (b[3], b[4]), 0.025, dz + 0.0005, "FCU_LINE", t, i)
        return True
    if cls in ("Pipe", "Pipe Fitting", "Pipe Assembly") and g in ("MEP_HYDRONIC", "MEP_PLUMBING") and e["path"] \
            and draw_path_pipe(L, e, i, k, dz, t):
        return True
    if cls in ("Pipe", "Pipe Assembly"):
        kind, data, size = bb_line(e["bb"])
        if kind == "riser":
            ring(L, data, max(0.16, size / 2 + 0.05), max(0.08, size / 2 - 0.02), dz + 0.001, k, t, i)
        else:
            line(L, data[0], data[1], pipe_w(dn_of(e)), dz, k, t, i)
        return True
    if cls == "Pipe Fitting":
        c, s = bbc(e), pipe_w(dn_of(e)) * 1.35
        L.poly(rect(c[0] - s / 2, c[1] - s / 2, c[0] + s / 2, c[1] + s / 2), dz, k, t, i)
        return True
    if cls == "Pipe Accessory":
        if g == "MEP_HYDRONIC" and not typ.startswith(("Isolation", "Control", "Balancing")):
            return False
        c, d = mid_dir(e) if e["path"] else (bbc(e), long_axis(e["bb"]))
        bowtie(L, c, d, 0.36, dz + 0.002, k, t, i)
        return True
    if cls == "Plumbing Fixture":
        b = e["bb"]
        closed(L, rect(b[0], b[1], b[3], b[4]), 0.03, dz, "FIX_LINE", t, i)
        if any(w in typ for w in ("WC", "Basin", "Urinal")):
            c, rx, ry = bbc(e), (b[3] - b[0]) * 0.3, (b[4] - b[1]) * 0.3
            el = [(c[0] + rx * math.cos(2 * math.pi * j / 20), c[1] + ry * math.sin(2 * math.pi * j / 20)) for j in range(20)]
            closed(L, el, 0.025, dz, "FIX_LINE", t, i)
        elif "Sink" in typ:
            closed(L, rect(b[0] + 0.08, b[1] + 0.08, b[3] - 0.08, b[4] - 0.08), 0.025, dz, "FIX_LINE", t, i)
        return True
    if cls == "Sprinkler":
        ring(L, bbc(e), 0.17, 0.09, dz + 0.002, k, t, i, 16)
        return True
    if cls == "Lighting Fixture":
        b = e["bb"]
        L.poly(rect(b[0], b[1], b[3], b[4]), dz, "LED_FILL", t, i)
        closed(L, rect(b[0], b[1], b[3], b[4]), 0.035, dz + 0.0005, "LED_LINE", t, i)
        return True
    if g == "MEP_ELECTRICAL":
        return draw_el(L, e, i, dz, t)
    return False


def long_axis(bb):
    return (1.0, 0.0) if (bb[3] - bb[0]) >= (bb[4] - bb[1]) else (0.0, 1.0)


def draw_path_pipe(L, e, i, k, dz, t):
    w = pipe_w(dn_of(e)) if e["sys"] != "SAN" else 0.11
    dashed = e["sys"] in ("HWR", "CHWR") and e["cls"] == "Pipe"
    dz = dz + (0.0003 if dashed else 0.0)
    p, drew = e["path"], False
    for a, b in zip(p, p[1:], strict=False):
        h = math.hypot(b[0] - a[0], b[1] - a[1])
        if h < 0.02:
            if abs(b[2] - a[2]) >= RISER_MIN:
                ring(L, (a[0], a[1]), max(0.16, w * 1.4), max(0.08, w * 0.7), dz + 0.001, k, t, i, 16)
                drew = True
            continue
        segs = dash_segs((a[0], a[1]), (b[0], b[1]), 0.6, 0.3) if dashed else [((a[0], a[1]), (b[0], b[1]))]
        for s0, s1 in segs:
            line(L, s0, s1, w, dz, k, t, i)
        drew = True
    return drew


def draw_hvac(L, e, i, k, dz, t):
    cls, typ, b = e["cls"] or "", e["typ"] or "", e["bb"]
    if k is None:
        return False
    if cls in ("Duct", "Duct Fitting"):
        hs = hsegs(e) if e["path"] else []
        w1, w2 = duct_w(e["size"])
        if not hs:
            if b[5] - b[2] > RISER_MIN:
                L.poly(rect(b[0], b[1], b[3], b[4]), dz, k + "_FILL", t, i)
                closed(L, rect(b[0], b[1], b[3], b[4]), 0.035, dz + 0.001, k, t, i)
                line(L, (b[0], b[1]), (b[3], b[4]), 0.025, dz + 0.001, k, t, i)
                line(L, (b[0], b[4]), (b[3], b[1]), 0.025, dz + 0.001, k, t, i)
                return True
            return False
        for a, c in hs:
            if len(hs) == 1 and abs(w1 - w2) > 1e-3:
                q1, q2 = seg_quad(a, c, w1 / 2), seg_quad(a, c, w2 / 2)
                q = [q1[0], q2[1], q2[2], q1[3]] if q1 and q2 else None
            else:
                q = seg_quad(a, c, w1 / 2, w1 / 2 if len(hs) > 1 else 0.0)
            if q:
                L.poly(q, dz, k + "_FILL", t, i)
                closed(L, q, 0.035, dz + 0.001, k, t, i)
        return True
    if cls == "Air Terminal":
        c = (e["path"][0][0], e["path"][0][1]) if e["path"] else bbc(e)
        s = 0.3
        sq = rect(c[0] - s, c[1] - s, c[0] + s, c[1] + s)
        L.poly(sq, dz + 0.002, "TERM_FILL", t, i)
        closed(L, sq, 0.03, dz + 0.0025, k, t, i)
        if k == "SA":
            line(L, sq[0], sq[2], 0.02, dz + 0.0025, k, t, i)
            line(L, sq[1], sq[3], 0.02, dz + 0.0025, k, t, i)
        else:
            for f in (-0.15, 0.0, 0.15):
                line(L, (c[0] - s, c[1] + f), (c[0] + s, c[1] + f), 0.02, dz + 0.0025, k, t, i)
        return True
    if cls == "Terminal Unit":
        L.poly(rect(b[0], b[1], b[3], b[4]), dz + 0.002, "TERM_FILL", t, i)
        closed(L, rect(b[0], b[1], b[3], b[4]), 0.035, dz + 0.0025, k, t, i)
        line(L, (b[0], b[1]), (b[3], b[4]), 0.025, dz + 0.0025, k, t, i)
        return True
    if cls == "Duct Accessory":
        if "Fire" in typ:
            closed(L, rect(b[0], b[1], b[3], b[4]), 0.035, dz + 0.0025, k, t, i)
            line(L, (b[0], b[1]), (b[3], b[4]), 0.03, dz + 0.0025, k, t, i)
            return True
        hs = hsegs(e)
        if hs:
            (a, c), w = hs[0], duct_w(e["size"])[0] + 0.1
            m, n = ((a[0] + c[0]) / 2, (a[1] + c[1]) / 2), math.dist(a, c)
            ux, uy = (c[0] - a[0]) / n, (c[1] - a[1]) / n
            line(L, (m[0] - uy * w / 2, m[1] + ux * w / 2), (m[0] + uy * w / 2, m[1] - ux * w / 2), 0.04, dz + 0.0025,
                 k, t, i)
            return True
    return False


def plan_footprint(L, obname, dz, fill, line_key, t, i):
    """Top-view footprint of a mesh: upward-facing triangles + their open boundary edges."""
    vs, tris = p5.mesh_world(bpy.data.objects[obname])
    keep = [tr for tr in tris if (vs[tr[1]].x - vs[tr[0]].x) * (vs[tr[2]].y - vs[tr[0]].y)
            - (vs[tr[1]].y - vs[tr[0]].y) * (vs[tr[2]].x - vs[tr[0]].x) > 1e-6]
    if not keep:
        return False
    pts = [(v.x, v.y) for v in vs]
    L.tris(pts, keep, dz, fill, t, i)
    edges = Counter(tuple(sorted(pq)) for tr in keep for pq in ((tr[0], tr[1]), (tr[1], tr[2]), (tr[2], tr[0])))
    for (p, q), n in edges.items():
        if n == 1:
            line(L, pts[p], pts[q], 0.03, dz + 0.001, line_key, t, i)
    return True


def draw_el(L, e, i, dz, t):
    cls, typ, b = e["cls"] or "", e["typ"] or "", e["bb"]
    box = rect(b[0], b[1], b[3], b[4])
    if cls in ("Cable Tray", "Busbar Trunking"):
        if b[5] - b[2] > RISER_MIN and max(b[3] - b[0], b[4] - b[1]) < 1.0:
            closed(L, box, 0.04, dz + 0.001, "ELP_LINE", t, i)
            line(L, box[0], box[2], 0.025, dz + 0.001, "ELP_LINE", t, i)
            line(L, box[1], box[3], 0.025, dz + 0.001, "ELP_LINE", t, i)
            return True
        if plan_footprint(L, e["ob"], dz, "ELP", "ELP_LINE", t, i):
            return True
        L.poly(box, dz, "ELP", t, i)
        closed(L, box, 0.035, dz + 0.001, "ELP_LINE", t, i)
        return True
    if cls == "Cable Tray Fitting":
        return plan_footprint(L, e["ob"], dz, "ELP", "ELP_LINE", t, i)
    if cls == "Electrical Equipment":
        L.poly(box, dz + 0.002, "ELP", t, i)
        closed(L, box, 0.04, dz + 0.0025, "ELP_LINE", t, i)
        if "Distribution Board" in typ:
            L.poly([box[0], box[1], box[2]], dz + 0.0024, "INK", t, i)
        return True
    return False


def draw_arrows(D, els, byid, dd, info):
    rules = [("HWF", 1), ("HWR", -1), ("CHWF", 1), ("CHWR", -1), ("Supply Air", 1), ("Return Air", -1)]
    for s, sign in rules:
        for wing in ("W", "E"):
            cand = [e for e in els if e["sys"] == s and e["cls"] in ("Pipe", "Duct") and "i" in e and e["path"]
                    and len(e["path"]) == 2 and e.get("parent") in byid and wing_of(e, dd) == wing]
            best = max(cand, key=hlen, default=None)
            if best is None or hlen(best) < 2.0:
                continue
            par = byid[best["parent"]]
            pp = [(q[0], q[1]) for q in par["path"]] if par["path"] else [bbc(par)]
            a, b = (best["path"][0][0], best["path"][0][1]), (best["path"][-1][0], best["path"][-1][1])
            up_first = min(math.dist(a, q) for q in pp) <= min(math.dist(b, q) for q in pp)
            s0, s1 = (a, b) if up_first else (b, a)
            n = math.dist(s0, s1)
            d = ((s1[0] - s0[0]) / n * sign, (s1[1] - s0[1]) / n * sign)
            m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            L = D[layer_of(best)]
            k = ckey(best)
            arrow(L, m, d, 0.75 if best["g"] == "MEP_HYDRONIC" else 0.95, DZ_ARROW, k, best["t"], best["i"])
            info["arrows"].append({"system": s, "wing": wing, "element": best["id"], "parent": best["parent"],
                                   "direction": "away from source" if sign > 0 else "toward source"})


def detail_window(els, P):
    import numpy as np
    pts = [(*w2s(*bbc(e)), 0.3 if e["cls"] in ("Lighting Fixture", "Sprinkler") else 1.0) for e in els if "i" in e]
    a = np.array(pts, dtype=float)
    best = None
    for u in np.arange(P["pu0"] + DETAIL_W / 2, P["pu1"] - DETAIL_W / 2 + 1e-6, 1.0):
        mu = np.abs(a[:, 0] - u) <= DETAIL_W / 2
        for v in np.arange(P["pv0"] + DETAIL_H / 2, P["pv1"] - DETAIL_H / 2 + 1e-6, 1.0):
            s = float(a[mu & (np.abs(a[:, 1] - v) <= DETAIL_H / 2), 2].sum())
            if best is None or s > best[0]:
                best = (s, float(u), float(v))
    _s, u, v = best
    return {"center_uv": (round(u, 2), round(v, 2)), "box": (u - DETAIL_W / 2, v - DETAIL_H / 2, u + DETAIL_W / 2,
                                                              v + DETAIL_H / 2), "weight": round(best[0], 1)}


def courtyards(dd):
    fr, off = dd["footprint_grid_rects"], dd.get("slab_edge_offset", 0.4)
    x0, x1 = fr["west_wing"][1] + off, fr["east_wing"][0] - off
    ly0, ly1 = fr["link"][2] - off, fr["link"][3] + off
    y_min, y_max = fr["west_wing"][2] - off, fr["west_wing"][3] + off
    out = {}
    for name, (ya, yb) in (("S", (y_min, ly0)), ("N", (ly1, y_max))):
        u0, v0 = w2s(x0, yb)
        u1, v1 = w2s(x1, ya)
        out[name] = (min(u0, u1) + 1.2, min(v0, v1) + 1.2, max(u0, u1) - 1.2, max(v0, v1) - 1.2)
    return out


def box_dist(p, boxes):
    return min(math.dist(p, nearest_on_box(b, p)) for b in boxes)


def near_target(e, boxes):
    """Point on the element (world XY) closest to the label regions, and its sheet distance."""
    pts = []
    for a, b in hsegs(e):
        n = max(1, int(math.dist(a, b) / 0.5))
        pts += [(a[0] + (b[0] - a[0]) * (k + 0.5) / n, a[1] + (b[1] - a[1]) * (k + 0.5) / n) for k in range(n)]
    p = min(pts or [bbc(e)], key=lambda q: box_dist(w2s(*q), boxes))
    return p, box_dist(w2s(*p), boxes)


def pick(pool, pred, prim, boxes):
    c = [e for e in pool if pred(e)]
    if not c:
        return None
    top = max(prim(e) for e in c)
    return min(((e, *near_target(e, boxes)) for e in c if prim(e) == top), key=lambda r: r[2])


def dn0(e):
    return dn_of(e) or 0


def tag_specs(els, dd, boxes):
    specs = []
    for wing in ("W", "E"):
        pool = [e for e in els if "i" in e and wing_of(e, dd) == wing and hsegs(e)]
        for s, pre in (("Supply Air", "SA"), ("Return Air", "RA")):
            r = pick(pool, lambda e, s=s: e["sys"] == s and e["cls"] == "Duct", lambda e: duct_w(e["size"])[0], boxes)
            if r:
                specs.append((f"{pre} {r[0]['size'].split()[0].split('>')[0]}", *r, pre))
        for f, rs in (("HWF", "HWR"), ("CHWF", "CHWR")):
            rf = pick(pool, lambda e, f=f: e["sys"] == f and e["cls"] == "Pipe", dn0, boxes)
            rr = pick(pool, lambda e, rs=rs: e["sys"] == rs and e["cls"] == "Pipe", dn0, boxes)
            if rf:
                a, b = dn_of(rf[0]), dn_of(rr[0]) if rr else None
                specs.append((f"{SYS_NAME[f]} F/R DN{a}" + (f"/{b}" if b and b != a else ""), *rf, f))
        r = pick(pool, lambda e: e["g"] == "MEP_FIRE" and e["cls"] in ("Pipe", "Pipe Assembly"), dn0, boxes)
        if r:
            specs.append((f"SPRINKLER MAIN DN{dn_of(r[0])}", *r, "SPR"))
        r = pick(pool, lambda e: e["cls"] == "Cable Tray", lambda e: 1, boxes)
        if r:
            specs.append(("CABLE TRAY 300x100", *r, "ELP_LINE"))
        for s, lab in (("DCW", "DCW"), ("SAN", "SOIL")):
            r = pick(pool, lambda e, s=s: e["sys"] == s and e["cls"] == "Pipe", dn0, boxes)
            if r:
                specs.append((f"{lab} DN{dn_of(r[0])}", *r, s))
    typ = [("FCU 4-PIPE (TYP.)", lambda e: e["cls"] == "Mechanical Equipment" and e["g"] == "MEP_HYDRONIC"),
           ("VAV BOX (TYP.)", lambda e: e["cls"] == "Terminal Unit"),
           ("4-WAY DIFFUSER 600x600 (TYP.)", lambda e: e["cls"] == "Air Terminal" and e["sys"] == "Supply Air"),
           ("LED 1200 35W (TYP.)", lambda e: e["cls"] == "Lighting Fixture"),
           ("SPRINKLER K80 (TYP.)", lambda e: e["cls"] == "Sprinkler"),
           ("DB-L03 LIGHTING + POWER", lambda e: "Distribution Board" in (e["typ"] or ""))]
    for k, (s, pred) in enumerate(typ):
        pool = [e for e in els if "i" in e and pred(e)]
        pool = [e for e in pool if wing_of(e, dd) == ("E" if k % 2 else "W")] or pool
        r = pick(pool, lambda e: True, lambda e: 1, boxes)
        if r:
            specs.append((s, *r, "INK"))
    return specs


def tags_main(D, T, els, A, dd, P, info):
    L, cy = D["ANNO_MAIN"], courtyards(dd)
    placed, leaders = [], []
    specs = tag_specs(els, dd, list(cy.values()))
    if T.cache is None:
        for s, *_r in specs:
            T.get(s)
        return
    for n, (s, e, tgt_w, _d, key) in enumerate(specs):
        tgt = w2s(*tgt_w)
        order = sorted(cy, key=lambda c, tu=tgt[0]: abs((cy[c][0] + cy[c][2]) / 2 - tu))
        res = None
        for c in order:
            res = place(T, s, MAIN_TXT, tgt, cy[c], placed, leaders, 0.28, 0.5)
            if res:
                break
        if res is None:
            continue
        box, (cu, cv), a = res
        t = n / max(1, len(specs))
        placed.append(box)
        text(L, T, s, MAIN_TXT, cu, cv, key, t, mask=0.28)
        if math.dist(a, tgt) > 0.05:
            sline(L, a, tgt, 0.045, DZ_ANNO, "LEADER", t)
            leaders.append((a, tgt))
        L.poly(circle(tgt_w, 0.18, 12), DZ_ANNO, "LEADER", t)
        info["labels_main"].append({"text": s, "element": e["id"], "box_uv": [round(x, 2) for x in box]})
    info["boxes_main"].extend(placed)


def tags_detail(D, T, els, A, win, info):
    L, box = D["ANNO_DETAIL"], win["box"]
    inner = (box[0] + 0.6, box[1] + 0.6, box[2] - 0.6, box[3] - 0.6)
    placed, leaders, t = [], [], 0.0

    def inwin(p, m=1.0):
        return box[0] + m <= p[0] <= box[2] - m and box[1] + m <= p[1] <= box[3] - m

    # fixed architectural IDs at their centres (shafts, lifts, stairs, lobby)
    fixed = [(k, b) for k, b in list(A["shafts"].items()) + list(A["lifts"].items()) + list(A["stairs"].items())]
    if "LOBBY" in A["zones"]:
        fixed.append(("LOBBY", A["zones"]["LOBBY"]))
    for k, b in fixed:
        c = w2s((b[0] + b[1]) / 2, (b[2] + b[3]) / 2)
        if not inwin(c, 0.8):
            continue
        bx = text_box(T, k, DET_TXT * 0.9, c[0], c[1])
        if any(overlap(bx, q, 0.05) for q in placed):
            continue
        placed.append(text(L, T, k, DET_TXT * 0.9, c[0], c[1], "INK_GREY", t, mask=0.05))
        info["labels_detail"].append({"text": k, "element": None, "box_uv": [round(x, 2) for x in placed[-1]]})
    cand = [e for e in els if "i" in e and inwin(w2s(*(mid_dir(e)[0] if hsegs(e) else bbc(e))))]
    specs = []

    def best(pred, keyf):
        c = [e for e in cand if pred(e)]
        return max(c, key=keyf, default=None)

    for s in ("HWF", "HWR", "CHWF", "CHWR", "DCW", "DHW", "DHWR", "SAN", "RW"):
        e = best(lambda e, s=s: e["sys"] == s and e["cls"] == "Pipe" and hsegs(e), lambda e: (dn_of(e) or 0, hlen(e)))
        if e:
            specs.append((f"{s} DN{dn_of(e)}", e, s))
    for s, pre in (("Supply Air", "SA"), ("Return Air", "RA")):
        e = best(lambda e, s=s: e["sys"] == s and e["cls"] == "Duct" and hsegs(e), lambda e: duct_w(e["size"])[0])
        if e:
            specs.append((f"{pre} {e['size'].split()[0].split('>')[0]}", e, pre))
    e = best(lambda e: e["g"] == "MEP_FIRE" and e["cls"] in ("Pipe", "Pipe Assembly") and hsegs(e),
             lambda e: (dn_of(e) or 0, hlen(e)))
    if e:
        specs.append((f"SPR DN{dn_of(e)}", e, "SPR"))
    singles = [("FCU 4-PIPE", lambda e: e["cls"] == "Mechanical Equipment" and e["g"] == "MEP_HYDRONIC", "INK"),
               ("VAV BOX", lambda e: e["cls"] == "Terminal Unit", "SA"),
               ("SA DIFFUSER 600x600", lambda e: e["cls"] == "Air Terminal" and e["sys"] == "Supply Air", "SA"),
               ("RA GRILLE 600x600", lambda e: e["cls"] == "Air Terminal" and e["sys"] == "Return Air", "RA"),
               ("FIRE DAMPER", lambda e: "Fire Damper" in (e["typ"] or ""), "INK"),
               ("PICV", lambda e: (e["typ"] or "").startswith("Control Valve"), "INK"),
               ("BALL VALVE", lambda e: (e["typ"] or "").startswith("Isolation Valve (Ball)"), "INK"),
               ("SPRINKLER K80 68°C", lambda e: e["cls"] == "Sprinkler", "SPR"),
               ("LED 1200 35W", lambda e: e["cls"] == "Lighting Fixture", "INK"),
               ("CABLE TRAY 300x100", lambda e: e["cls"] == "Cable Tray" and hsegs(e), "ELP_LINE"),
               ("DB-L03", lambda e: "Distribution Board" in (e["typ"] or ""), "INK"),
               ("BUSBAR RISER 1600 A", lambda e: e["cls"] == "Busbar Trunking", "INK")]
    for s, pred, key in singles:
        c = sorted((e for e in cand if pred(e)), key=lambda e: e["id"])
        if c:
            specs.append((s, c[len(c) // 2], key))
    if T.cache is None:
        for s, _e, _k in specs:
            T.get(s)
        return
    targets = [w2s(*(mid_dir(e)[0] if hsegs(e) else bbc(e))) for _s, e, _k in specs]
    for n, (s, e, key) in enumerate(specs):
        tgt_w = mid_dir(e)[0] if hsegs(e) else bbc(e)
        tgt = w2s(*tgt_w)
        res = place(T, s, DET_TXT, tgt, inner, placed, leaders, 0.07, 0.15, near=4.5, avoid=targets)
        if res is None:
            continue
        bx, (cu, cv), a = res
        t = (n + 1) / (len(specs) + 1)
        placed.append(bx)
        text(L, T, s, DET_TXT, cu, cv, key, t, mask=0.07)
        if math.dist(a, tgt) > 0.03:
            sline(L, a, tgt, 0.018, DZ_ANNO, "LEADER", t)
            leaders.append((a, tgt))
        L.poly(circle(tgt_w, 0.05, 10), DZ_ANNO, "LEADER", t)
        info["labels_detail"].append({"text": s, "element": e["id"], "box_uv": [round(x, 2) for x in bx]})
    info["boxes_detail"] = placed


# =============================================================================
# 6. BLENDER OBJECTS (materials, layer meshes, reveal modifier, cameras, controller)
# =============================================================================
def colour_table(colours):
    C, src = {}, {}
    for k, h in SYSTEM_DEFAULT.items():
        if k in colours:
            C[k], src[k] = colours[k][0], colours[k][1]
        else:
            C[k], src[k] = hex_lin(h), "default (no L03 element)"
    for k, h in NEUTRAL.items():
        C[k] = hex_lin(h)
    C["SA_FILL"], C["RA_FILL"] = tint(C["SA"], 0.30), tint(C["RA"], 0.30)
    C["ELP_LINE"] = shade(C["ELP"], 0.55)
    return C, src


def make_material(key, c):
    name = "DWG_" + key
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = (*c, 1.0)
    if m.node_tree is None:
        with contextlib.suppress(AttributeError):  # use_nodes is deprecated in Blender 5.x
            m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*c, 1.0)
    em.inputs["Strength"].default_value = 1.0
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(em.outputs[0], out.inputs["Surface"])
    m["HBC_DWG"] = True
    return m


def reveal_group():
    ng = bpy.data.node_groups.new(GN_NAME, "GeometryNodeTree")
    ng.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    sp = ng.interface.new_socket("Progress", in_out="INPUT", socket_type="NodeSocketFloat")
    sp.default_value, sp.min_value, sp.max_value = 1.0, 0.0, 1.0
    ng.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    gi, go = ng.nodes.new("NodeGroupInput"), ng.nodes.new("NodeGroupOutput")
    na = ng.nodes.new("GeometryNodeInputNamedAttribute")
    na.data_type = "FLOAT"
    na.inputs["Name"].default_value = "reveal_t"
    cmp = ng.nodes.new("FunctionNodeCompare")
    cmp.data_type, cmp.operation = "FLOAT", "GREATER_THAN"
    dl = ng.nodes.new("GeometryNodeDeleteGeometry")
    dl.domain = "FACE"
    ng.links.new(gi.outputs[0], dl.inputs["Geometry"])
    ng.links.new(na.outputs["Attribute"], cmp.inputs[0])
    ng.links.new(gi.outputs[1], cmp.inputs[1])
    ng.links.new(cmp.outputs["Result"], dl.inputs["Selection"])
    ng.links.new(dl.outputs["Geometry"], go.inputs[0])
    return ng, sp.identifier


def set_input(mod, ident, value):
    """Geometry-nodes modifier input (Blender 5.x: modifier.properties.inputs.<id>.value; older: mod[id])."""
    props = getattr(mod, "properties", None)
    if props is not None and hasattr(props.inputs, ident):
        getattr(props.inputs, ident).value = value
    else:
        mod[ident] = value


def build_objects(D, C, root):
    mats = {k: make_material(k, c) for k, c in C.items()}
    ng, ident = reveal_group()
    obs = {}
    for n in LAYERS:
        L = D[n]
        coll = bpy.data.collections.new("DWG_" + n)
        root.children.link(coll)
        me = bpy.data.meshes.new("DWG_" + n)
        me.from_pydata(L.v, [], L.f)
        me.update()
        if L.f:
            me.polygons.foreach_set("material_index", L.m)
            t0, t1 = min(L.t), max(L.t)
            rt = [0.999 * (t - t0) / (t1 - t0) if t1 > t0 else 0.0 for t in L.t]
            me.attributes.new("reveal_t", "FLOAT", "FACE").data.foreach_set("value", rt)
            me.attributes.new("elem_idx", "INT", "FACE").data.foreach_set("value", L.e)
        for k in L.keys:
            me.materials.append(mats[k])
        ob = bpy.data.objects.new("DWG_" + n, me)
        coll.objects.link(ob)
        ob["HBC_DWG_LAYER"] = n
        mod = ob.modifiers.new(MOD_NAME, "NODES")
        mod.node_group = ng
        set_input(mod, ident, 1.0)
        obs[n] = ob
    return obs, mats, ident


def ortho_cam(name, coll, center_uv, scale, rot):
    cd = bpy.data.cameras.new(name)
    cd.type, cd.ortho_scale, cd.clip_start, cd.clip_end, cd.sensor_fit = "ORTHO", scale, 1.0, 150.0, "AUTO"
    ob = bpy.data.objects.new(name, cd)
    coll.objects.link(ob)
    x, y = s2w(*center_uv)
    ob.location, ob.rotation_euler = (x, y, Z0 + 60.0), rot
    return ob


CONTROLLER = '''"""HORIZON BUSINESS CENTER - Stage 09.1 drawing controller (2D plan layers, modes, reveal).

    dwg = bpy.data.texts["HBC_Stage9_1_Drawing.py"].as_module()
    dwg.mode("DRAWING_2D")        # DRAWING_2D, DETAIL, ARCH_ONLY, MODEL_3D (Stage 07 preset + camera back)
    dwg.show("HVAC", False)       # one drawing layer on / off (object hide flags, keyframeable)
    dwg.progress("HEATING", 0.4)  # progressive reveal 0..1 (geometry-nodes input, keyframeable)
Drawing modes hide the 3D model by object hide flags only; MODEL_3D restores them.
"""
import bpy

ROOT = __ROOT__
LAYERS = __LAYERS__
MODES = __MODES__
MODE_CAM = __MODE_CAM__
MODEL_CAMERA = __MODEL_CAMERA__
MOD, SOCKET = __MOD__, __SOCKET__
RENDERABLE = {"MESH", "CURVE", "SURFACE", "META", "FONT", "CURVES", "POINTCLOUD", "VOLUME", "GREASEPENCIL"}


def layer_object(name):
    return bpy.data.objects["DWG_" + name]


def show(name, state=True):
    ob = layer_object(name)
    ob.hide_viewport = ob.hide_render = not state


def progress(name, value):
    mod = layer_object(name).modifiers[MOD]
    props = getattr(mod, "properties", None)
    if props is not None and hasattr(props.inputs, SOCKET):
        getattr(props.inputs, SOCKET).value = float(value)
    else:
        mod[SOCKET] = float(value)
    mod.id_data.update_tag()


def progress_path():
    """RNA data path of the reveal input on a layer object, for keyframe_insert in Stage 09.2."""
    return f'modifiers["{MOD}"].properties.inputs.{SOCKET}.value'


def _model_hidden(hidden, sc):
    keep = {o.name for o in bpy.data.collections[ROOT].all_objects}
    obs = bpy.data.objects
    hv, hr = [False] * len(obs), [False] * len(obs)
    obs.foreach_get("hide_viewport", hv)
    obs.foreach_get("hide_render", hr)
    extra, new = set(sc.get("HBC_S91_HIDDEN_EXTRA", [])), set()
    for k, ob in enumerate(obs):
        if ob.name in keep or ob.type not in RENDERABLE:
            continue
        classified = "HBC_VIS_GROUP" in ob
        if hidden:
            if not classified and not (hv[k] and hr[k]):
                new.add(ob.name)
            hv[k] = hr[k] = True
        elif not classified and ob.name in extra:
            hv[k] = hr[k] = False
    obs.foreach_set("hide_viewport", hv)
    obs.foreach_set("hide_render", hr)
    if len(obs):
        obs[0].hide_viewport = obs[0].hide_viewport
    sc["HBC_S91_HIDDEN_EXTRA"] = sorted(extra | new) if hidden else []


def mode(name, scene=None):
    sc = scene or bpy.context.scene
    if name == "MODEL_3D":
        for n in LAYERS:
            show(n, False)
        _model_hidden(False, sc)
        vis = bpy.data.texts["HBC_Stage7_Visibility.py"].as_module()
        vis.preset(sc.get("HBC_VIS_PRESET", "MEP_EXPOSED"), sc)
        cam = bpy.data.objects.get(MODEL_CAMERA)
    else:
        _model_hidden(True, sc)
        for n in LAYERS:
            show(n, n in MODES[name])
        cam = bpy.data.objects.get(MODE_CAM[name])
    if cam is not None:
        sc.camera = cam
    sc["HBC_S91_MODE"] = name
    return name


if __name__ == "__main__":
    mode("DRAWING_2D")
'''


def controller_text(model_cam, ident):
    rep = {"__ROOT__": repr(ROOT), "__LAYERS__": repr(LAYERS), "__MODES__": repr(dict(MODES)),
           "__MODE_CAM__": repr(MODE_CAM), "__MODEL_CAMERA__": repr(model_cam), "__MOD__": repr(MOD_NAME),
           "__SOCKET__": repr(ident)}
    s = CONTROLLER
    for k, v in rep.items():
        s = s.replace(k, v)
    return s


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
    for m in [m for m in bpy.data.materials if m.get("HBC_DWG")]:
        bpy.data.materials.remove(m)
    if bpy.data.node_groups.get(GN_NAME):
        bpy.data.node_groups.remove(bpy.data.node_groups[GN_NAME])
    for n in (TXT_J, TXT_C, TXT_I, TXT_S8):
        if bpy.data.texts.get(n):
            bpy.data.texts.remove(bpy.data.texts[n])
    return found


# =============================================================================
# 7. CHECKS, REPORT, MAIN
# =============================================================================
def checks(D, els, P, obs, ident, info):
    fr, cz = P["frame"], P["counters"]
    out_frame = in_counters = 0
    for L in D.values():
        for f, key in zip(L.f, L.k_of, strict=False):
            if key == "PAPER":
                continue
            x, y, _z = L.v[f[0]]
            u, v = w2s(x, y)
            out_frame += not (fr[0] <= u <= fr[2] and fr[1] <= v <= fr[3])
            in_counters += cz[0] <= u <= cz[2] and cz[1] <= v <= cz[3]
    bad = []
    for e in els:
        if "i" not in e:
            continue
        ext = D[layer_of(e)].ext.get(e["i"])
        b = e["bb"]
        if ext and not (ext[0] >= b[0] - 0.5 and ext[1] >= b[1] - 0.5 and ext[2] <= b[3] + 0.5 and ext[3] <= b[4] + 0.5):
            bad.append(e["id"])

    def overlaps(boxes):
        return sum(overlap(a, b, -0.01) for k, a in enumerate(boxes) for b in boxes[k + 1:])

    ob = obs["HEATING"]
    full = len(ob.data.polygons)
    set_input(ob.modifiers[MOD_NAME], ident, 0.5)
    ob.update_tag()
    bpy.context.view_layer.update()
    half = len(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.polygons)
    set_input(ob.modifiers[MOD_NAME], ident, 1.0)
    ob.update_tag()
    bpy.context.view_layer.update()
    return OrderedDict([("faces_outside_frame", out_frame), ("faces_in_counters_zone", in_counters),
                        ("elements_off_their_3d_footprint", len(bad)), ("off_footprint_ids", bad[:10]),
                        ("main_annotation_overlaps", overlaps(info["boxes_main"])),
                        ("detail_label_overlaps", overlaps(info["boxes_detail"])),
                        ("reveal_test_heating_faces", {"progress_1": full, "progress_0_5": half,
                                                       "ok": 0 < half < full})])


def previews(ctl, out_dir):
    sc = bpy.context.scene
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = RES[0], RES[1], 100
    sc.render.film_transparent = False
    engine = "BLENDER_EEVEE"
    try:
        sc.render.engine = engine
        sc.eevee.taa_render_samples = 32
    except (TypeError, AttributeError):
        engine = "BLENDER_WORKBENCH"
        sc.render.engine = engine
    os.makedirs(out_dir, exist_ok=True)
    done = []
    for name, md in PREVIEWS:
        ctl.mode(md)
        sc.render.filepath = os.path.join(out_dir, name)
        bpy.ops.render.render(write_still=True)
        done.append(name)
    return engine, done


def main():
    global CX, CY
    a = p4.parse_args(sys.argv)
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    prev_dir = argv[argv.index("--previews") + 1] if "--previews" in argv else None
    t0 = time.time()
    p5.install_hooks()
    src = bpy.data.filepath
    out = os.path.abspath(a["out"] or os.path.join(os.path.dirname(src) or HERE, DEFAULT_OUT))
    if src and os.path.abspath(src) == out:
        raise RuntimeError("Output path equals the input file; refusing to overwrite the input stage.")
    sc = bpy.context.scene
    if sc.get("HBC_Stage") != 7 or not bpy.data.texts.get("HBC_Stage7_Visibility.py"):
        raise RuntimeError("Stage 07 model expected (scene HBC_Stage = 7 with the Stage 07 visibility controller).")
    rep_dir = os.path.abspath(a["reports"] or os.path.join(HERE, REPORT_DIR))
    if rollback():
        print("Stage 09.1: previous drawing removed")
    before = {"objects": len(bpy.data.objects), "meshes": len(bpy.data.meshes), "materials": len(bpy.data.materials),
              "cameras": sorted(o.name for o in bpy.data.objects if o.type == "CAMERA")}
    cam0 = bpy.data.objects[SRC_CAM]
    m0 = p5.world_matrix(cam0)
    CX, CY = m0.translation.x, m0.translation.y
    rot = tuple(m0.to_euler())
    model_cam = sc.camera.name if sc.camera else SRC_CAM
    dd = json.loads(bpy.data.texts["HBC_DesignData.json"].as_string())
    plb_paths = {}
    pf = os.path.join(HERE, "HBC_Stage4_Reports", "HBC_Plumbing_Elements.json")
    if os.path.isfile(pf):
        with open(pf, encoding="utf-8") as fh:
            plb_paths = {r["id"]: r.get("path") for r in json.load(fh)["elements"] if r.get("path")}
    els, colours = scan(plb_paths)
    A = architecture(dd)
    C, csrc = colour_table(colours)
    P = sheet_layout(A)
    print(f"Stage 09.1: {len(els)} L03 elements, {len(A['cuts'])} cut objects ({time.time() - t0:.1f} s)")
    T1 = Metrics()
    build(T1, [dict(e) for e in els], A, C, dd, P)
    T2 = Metrics(measure(T1.req))
    D, idx, info = build(T2, els, A, C, dd, P)
    root = bpy.data.collections.new(ROOT)
    sc.collection.children.link(root)
    obs, mats, ident = build_objects(D, C, root)
    cc = bpy.data.collections.new(CAM_COLL)
    root.children.link(cc)
    fr = P["frame"]
    cams = {CAM_FULL: ortho_cam(CAM_FULL, cc, ((fr[0] + fr[2]) / 2, (fr[1] + fr[3]) / 2), P["W"], rot),
            CAM_DETAIL: ortho_cam(CAM_DETAIL, cc, info["detail_window"]["center_uv"], DETAIL_W, rot)}
    zone = bpy.data.objects.new("S91_COUNTERS_ZONE", None)
    cz = P["counters"]
    zone.empty_display_type, zone.location = "CUBE", (*s2w((cz[0] + cz[2]) / 2, (cz[1] + cz[3]) / 2), Z0 + 0.03)
    zone.scale = ((cz[3] - cz[1]) / 2, (cz[2] - cz[0]) / 2, 0.01)
    cc.objects.link(zone)
    print(f"Stage 09.1: drawing built ({time.time() - t0:.1f} s)")
    K = checks(D, els, P, obs, ident, info)
    p4.write_text_block(TXT_C, controller_text(model_cam, ident))
    p4.write_text_block(TXT_I, json.dumps({"elements": idx, "labels_main": info["labels_main"],
                                           "labels_detail": info["labels_detail"], "flow_arrows": info["arrows"]},
                                          indent=1, ensure_ascii=False))
    s8 = os.path.join(HERE, "HBC_Stage8_Reports", TXT_S8)
    if os.path.isfile(s8):
        with open(s8, encoding="utf-8") as fh:
            p4.write_text_block(TXT_S8, fh.read())
    ctl = bpy.data.texts[TXT_C].as_module()
    ctl.mode("DRAWING_2D")
    after = {"objects": len(bpy.data.objects), "meshes": len(bpy.data.meshes), "materials": len(bpy.data.materials),
             "cameras": sorted(o.name for o in bpy.data.objects if o.type == "CAMERA")}
    px = P["px"]
    per_layer = OrderedDict()
    for n in LAYERS:
        L = D[n]
        per_layer[n] = {"object": "DWG_" + n, "faces": len(L.f), "source_elements": len({e for e in L.e if e >= 0}),
                        "materials": ["DWG_" + k for k in L.keys]}
    J = OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "09.1 Technical 2D drawing preparation (L03)"),
        ("disclaimer", DISCLAIMER), ("generated", time.strftime("%Y-%m-%d %H:%M:%S")),
        ("input", {"file": os.path.basename(src), "md5": p4.file_md5(src) if src and os.path.isfile(src) else None,
                   "opened_read_only": True}),
        ("output", os.path.basename(out)),
        ("method", OrderedDict([
            ("plane", f"flat geometry in z = {Z0:.3f} (L03 FFL + 0.01) at true model XY; orientation and centre of "
                      f"{SRC_CAM}"),
            ("architecture", f"mesh section of the L03 columns, cores and facade at z = {CUT_Z:.3f}; slab edge and "
                             f"voids from the L03 slab at z = {SLAB_CUT_Z:.3f}; lifts / stairs / shafts by design data"),
            ("mep", "HYD and HVAC from the element paths stored on the objects, Stage 04 pipes from the record paths, "
                    "fittings / FP / EL from the objects' world bounding boxes; supports, hangers and packers "
                    "not drawn"),
            ("grid_dimensions", "grid lines where design grid values coincide with L03 column centres; chains measure "
                                "column-grid spacing and the slab outline"),
            ("flow_arrows", "network parent chain: flow / supply away from the source, return toward the source"),
            ("text", f"{FONT_USED[0]} converted to triangles and merged into the layer meshes (no live text objects, "
                     "no font file stored)"),
            ("reveal", f"per-face attribute reveal_t (0..1 per layer) + geometry-nodes modifier {MOD_NAME} "
                       f"(group {GN_NAME}, input Progress, keyframeable); elem_idx -> {TXT_I}"),
            ("reveal_keyframe_path", f'modifiers["{MOD_NAME}"].properties.inputs.{ident}.value')])),
        ("source_camera", {"name": SRC_CAM, "center_xy": [round(CX, 3), round(CY, 3)],
                           "rotation_deg": [round(math.degrees(r), 2) for r in rot],
                           "ortho_scale": round(cam0.data.ortho_scale, 2)}),
        ("cameras", [{"name": CAM_FULL, "ortho_scale": round(P["W"], 2),
                      "center_xy": [round(c, 3) for c in cams[CAM_FULL].location[:2]], "purpose": "full sheet 16:9"},
                     {"name": CAM_DETAIL, "ortho_scale": DETAIL_W,
                      "center_xy": [round(c, 3) for c in cams[CAM_DETAIL].location[:2]],
                      "purpose": "dense-area close-up", "window_weight": info["detail_window"]["weight"]}]),
        ("sheet", OrderedDict([
            ("frame_uv", [round(x, 2) for x in P["frame"]]), ("width_m", round(P["W"], 2)),
            ("height_m", round(P["H"], 2)), ("metres_per_pixel_1920", round(px, 4)),
            ("plan_zone_uv", [round(x, 2) for x in P["zone"]]), ("right_panel_uv", [round(x, 2) for x in P["right"]]),
            ("counters_zone_uv", [round(x, 2) for x in cz]),
            ("counters_zone_frame_fraction", [round((cz[0] - fr[0]) / P["W"], 4), round((cz[1] - fr[1]) / P["H"], 4),
                                              round((cz[2] - fr[0]) / P["W"], 4), round((cz[3] - fr[1]) / P["H"], 4)]),
            ("counters_zone_object", "S91_COUNTERS_ZONE (empty, not rendered)"),
            ("uv_to_world", "x = CX + v, y = CY - u (u right, v up in the plan camera image)")])),
        ("text_cap_height_px_1080p", {"main_tags": round(0.72 * MAIN_TXT / px, 1),
                                      "dimensions": round(0.72 * DIM_TXT / px, 1),
                                      "grid_bubbles": round(0.72 * BUB_TXT / px, 1),
                                      "legend": round(0.72 * LEG_TXT / px, 1), "title": round(0.72 * 2.5 / px, 1),
                                      "detail_tags_in_detail_camera": round(0.72 * DET_TXT / (DETAIL_W / RES[0]), 1)}),
        ("layers", per_layer), ("modes", {k: v for k, v in MODES.items()}),
        ("colours", {k: {"hex": lin_hex(C[k]), "source": csrc.get(k, "drawing neutral")} for k in C}),
        ("grid", {"x": dict(A["grid_x"]), "y": dict(A["grid_y"]), **A["grid_check"]}),
        ("dimensions_mm", info["dimensions_mm"]), ("slab_voids", dict(A["hole_kinds"])),
        ("arch_fills_skipped_by_area_check", A["fill_skipped"]),
        ("labels", {"main": len(info["labels_main"]), "detail": len(info["labels_detail"]),
                    "flow_arrows": len(info["arrows"])}),
        ("checks", K),
        ("model_preserved", {"objects_before": before["objects"], "objects_after": after["objects"],
                             "materials_before": before["materials"], "materials_after": after["materials"],
                             "existing_cameras_kept": all(c in after["cameras"] for c in before["cameras"]),
                             "new_cameras": sorted(set(after["cameras"]) - set(before["cameras"])),
                             "scene_camera_before": model_cam, "saved_mode": "DRAWING_2D"}),
        ("stage8_statistics", {"text_block": TXT_S8, "use": "Stage 09.2 counters in the counters zone"}),
        ("previews", [n for n, _m in PREVIEWS]),
        ("known_limitations", [
            "Project north assumed = model +Y (no survey orientation in the data).",
            "Plan shows L03 only; ceilings, partitions, doors and furniture are not modelled.",
            "Pipe and duct line widths are drawing weights, not scaled diameters (ducts at true width).",
            "Detail tags are sized for the close-up camera and hidden in the full-sheet view.",
            "Supports, hangers, packers and small accessories (air vents, drains) are not drawn.",
        ]),
        ("open_items_carried", {"stage_03_3": {"hydraulic_trapeze_support_pairs_intersecting": 24,
                                               "structural_openings_awaiting_approval": 28,
                                               "anchor_details_awaiting_confirmation": 96},
                                "stage_04": 18, "stage_05": 2, "stage_06": 19}),
    ])
    js = json.dumps(J, indent=1, ensure_ascii=False)
    p4.write_text_block(TXT_J, js)
    os.makedirs(rep_dir, exist_ok=True)
    with open(os.path.join(rep_dir, TXT_J), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(js)
    print("Stage 09.1 checks:", json.dumps(K))
    print("Stage 09.1 layers:", json.dumps({k: v["faces"] for k, v in per_layer.items()}))
    sc["HBC_Stage91_prev_stage"] = sc.get("HBC_Stage", 7)
    sc["HBC_Stage"] = STAGE
    if a["save"] and bpy.app.background:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out, compress=True)
        print(f"Stage 09.1: saved {out}")
    if prev_dir:
        print("Stage 09.1 previews (not saved in the .blend):", previews(ctl, prev_dir))
    print(f"Stage 09.1: total {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()
