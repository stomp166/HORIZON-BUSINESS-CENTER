"""
===============================================================================
 HORIZON BUSINESS CENTER  -  BIM MEP ENGINEERING PRESENTATION
 STAGE 2 : HVAC ENGINEERING MODEL (supply + return air, VAV system)
-------------------------------------------------------------------------------
 Target   : Blender 5.3.1 (bpy + Python standard library only)
 Requires : Stage 1 model in the open file (HORIZON_BC_STAGE_01.blend) with the
            text block "HBC_DesignData.json".
 Re-run   : safe. Only Stage-2 data (collection "HVAC_SYSTEMS" and HBC_HVAC_*
            text blocks) is removed and rebuilt. Stage 1 geometry is never
            edited; its integrity is verified at the end of every run.

 HOW TO RUN
   Open HORIZON_BC_STAGE_01.blend > Scripting workspace > open this file >
   Run Script. A summary is printed to the system console (Window > Toggle
   System Console); full reports are written to the Text Editor.

 OUTPUTS
   Collections : HVAC_SYSTEMS > HVAC_00_ROOF_PLANT, HVAC_01_RISERS,
                 HVAC_L01..L06 (_SUPPLY_AIR/_RETURN_AIR/_TERMINALS/_SUPPORTS),
                 HVAC_90_CLASH_MARKERS, HVAC_99_VIEWS
   Text blocks : HBC_HVAC_Elements.json   - per-element metadata, centreline
                                            paths, CAD layers, draw order
                 HBC_HVAC_Quantities.json - airflows, duct lengths, counts,
                                            supports, design checks
                 HBC_HVAC_ClashReport.txt - preliminary clash detection
   Cameras     : CAM_HVAC_Interior_L03, CAM_HVAC_Building_Perspective (static;
                 the Stage-1 isometric camera stays the active camera)
   VIEW_MODE   : "EXPOSED" excludes the *_ENVELOPE collections from the view
                 layer and hides RF_SLAB / RF_PARAPET (visibility flags only);
                 "FULL" shows them again. A light-grey camera backdrop is added
                 to the world (camera rays only - lighting unchanged).

 SYSTEM CONCEPT (per wing, mirrored west/east)
   AHU on link roof -> supply riser in core shaft HVAC-W/E -> per floor: cross
   main through the existing core-wall opening (fire damper) -> two supply
   mains along the wing -> VAV boxes -> discharge plenums -> round ducts ->
   4-way ceiling diffusers.  Return grilles -> return mains -> wing-tip risers
   MS-SW/NW (MS-SE/NE) -> roof return ducts -> AHU.
   All horizontal ductwork runs below the 700 mm beams (duct top 40 mm and
   flanges 20 mm under the beam soffit, duct bottom 80 mm above the 2.80 m
   ceiling and 30 mm above the sill of the Stage-1 builder's-work openings).

 DESIGN INPUTS (used to compute every flow, size and velocity reported):
   supply rate perimeter 3.0 L/s.m2, interior 1.8 L/s.m2; return 90 % of
   supply; max velocity: mains >=1.5 m3/s 10 m/s, >=0.5 m3/s 8 m/s,
   other 6 m/s; risers 9 m/s.
===============================================================================
"""

import bpy
import bmesh
import json
import math
import time
from collections import defaultdict
from mathutils import Vector
from mathutils.bvhtree import BVHTree

# =============================================================================
# 1. CONFIGURATION
# =============================================================================
VIEW_MODE = "EXPOSED"          # "EXPOSED": facade + roof slab hidden | "FULL"
STAGE1_ROOT = "HORIZON_BUSINESS_CENTER"
HVAC_ROOT = "HVAC_SYSTEMS"
DESIGN_TEXT = "HBC_DesignData.json"
OUT_TEXTS = ("HBC_HVAC_Elements.json", "HBC_HVAC_Quantities.json", "HBC_HVAC_ClashReport.txt")

RATE_PERIM, RATE_INT = 3.0, 1.8            # L/s per m2
RA_FRACTION = 0.90
MAIN_H = 0.28                               # horizontal duct depth under beams
ROOF_RA_H, ROOF_SA = 0.60, 1.10             # roof return depth / square supply
SR_D, RR_D = 0.90, 0.80                     # supply / return riser depth
FL_O, FL_T = 0.020, 0.030                   # flange overstand / thickness
JOINT_RECT, JOINT_ROUND = 1.50, 3.00        # fabrication section lengths
HANGER_SPACING = 2.40
SOFT_CLEARANCE = 0.015                      # soft-clash threshold (m)
AHU_L, AHU_W, AHU_H = 10.2, 3.4, 3.0        # rooftop AHU casing (m)
BACKDROP = (0.70, 0.715, 0.735)             # camera-visible background (linear RGB)

SYS_NAME = {"SA": "Supply Air", "RA": "Return Air"}


def v_max(q, riser=False):
    if riser:
        return 9.0
    return 10.0 if q >= 1.5 else (8.0 if q >= 0.5 else 6.0)


def rect_width(q, h, riser=False, w_max=None):
    """Width (m) of a rectangular duct of depth h for flow q (m3/s)."""
    w = math.ceil(q / (v_max(q, riser) * h) / 0.05 - 1e-9) * 0.05
    w = max(0.20, w)
    return min(w, w_max) if w_max else w


def round_dia(q_ls):
    for d, cap in ((0.160, 60), (0.200, 100), (0.250, 180), (0.315, 280), (0.355, 400)):
        if q_ls <= cap:
            return d
    return 0.400


# =============================================================================
# 2. GEOMETRY ACCUMULATOR
# =============================================================================
def frame(d):
    """Section axes (u, v) for a duct running along d."""
    d = Vector(d).normalized()
    if abs(d.z) > 0.9:
        return Vector((1, 0, 0)), Vector((0, 1, 0))
    return Vector((0, 0, 1)).cross(d).normalized(), Vector((0, 0, 1))


def rect_ring(c, u, v, su, sv):
    return [c - u * su / 2 - v * sv / 2, c + u * su / 2 - v * sv / 2,
            c + u * su / 2 + v * sv / 2, c - u * su / 2 + v * sv / 2]


class Acc:
    """Collects closed polyhedra with per-face material slot indices."""

    def __init__(self):
        self.v, self.f, self.m = [], [], []
        self.mi = 0

    def loft(self, rings, cap=True):
        b, k = len(self.v), len(rings[0])
        for r in rings:
            self.v += [tuple(p) for p in r]
        for i in range(len(rings) - 1):
            for a in range(k):
                self.f.append((b + i * k + a, b + i * k + (a + 1) % k,
                               b + (i + 1) * k + (a + 1) % k, b + (i + 1) * k + a))
                self.m.append(self.mi)
        if cap:
            n = len(rings) - 1
            self.f.append(tuple(b + a for a in reversed(range(k))))
            self.f.append(tuple(b + n * k + a for a in range(k)))
            self.m += [self.mi, self.mi]

    def box(self, x0, x1, y0, y1, z0, z1):
        x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
        if min(x1 - x0, y1 - y0, z1 - z0) < 1e-5:
            return
        self.loft([[Vector((x0, y0, z0)), Vector((x1, y0, z0)), Vector((x1, y1, z0)), Vector((x0, y1, z0))],
                   [Vector((x0, y0, z1)), Vector((x1, y0, z1)), Vector((x1, y1, z1)), Vector((x0, y1, z1))]])

    def cbox(self, c, sx, sy, sz):
        self.box(c[0] - sx / 2, c[0] + sx / 2, c[1] - sy / 2, c[1] + sy / 2, c[2] - sz / 2, c[2] + sz / 2)

    def rect_run(self, p0, p1, su, sv):
        """Straight rectangular body from p0 to p1 (section su x sv in frame())."""
        p0, p1 = Vector(p0), Vector(p1)
        u, v = frame(p1 - p0)
        self.loft([rect_ring(p0, u, v, su, sv), rect_ring(p1, u, v, su, sv)])

    def rect_taper(self, p0, p1, s0, s1):
        u, v = frame(Vector(p1) - Vector(p0))
        self.loft([rect_ring(Vector(p0), u, v, *s0), rect_ring(Vector(p1), u, v, *s1)])

    def flange(self, c, d, su, sv):
        d = Vector(d).normalized()
        self.rect_run(Vector(c) - d * FL_T / 2, Vector(c) + d * FL_T / 2, su + 2 * FL_O, sv + 2 * FL_O)

    def cyl(self, p0, p1, r, seg=16):
        p0, p1 = Vector(p0), Vector(p1)
        u, v = frame(p1 - p0)
        ring = lambda c: [c + (u * math.cos(2 * math.pi * k / seg) + v * math.sin(2 * math.pi * k / seg)) * r
                          for k in range(seg)]
        self.loft([ring(p0), ring(p1)])

    def tube(self, p0, p1, r_in, r_out, seg=16):
        """Closed annular band (e.g. strap, coupling) around a round duct."""
        p0, p1 = Vector(p0), Vector(p1)
        u, v = frame(p1 - p0)
        b = len(self.v)
        for c, r in ((p0, r_out), (p1, r_out), (p1, r_in), (p0, r_in)):
            self.v += [tuple(c + (u * math.cos(2 * math.pi * k / seg) + v * math.sin(2 * math.pi * k / seg)) * r)
                       for k in range(seg)]
        for i in range(4):
            j = (i + 1) % 4
            for a in range(seg):
                self.f.append((b + i * seg + a, b + i * seg + (a + 1) % seg, b + j * seg + (a + 1) % seg,
                               b + j * seg + a))
                self.m.append(self.mi)

    def elbow(self, P, d1, d2, R, W, H, n=8):
        """90-degree rectangular elbow at corner P, from direction d1 to d2."""
        P, d1, d2 = Vector(P), Vector(d1).normalized(), Vector(d2).normalized()
        b = d1.cross(d2).normalized()
        sb, sn = (H, W) if abs(b.z) > 0.9 else (W, H)
        C = P - d1 * R + d2 * R
        rings = []
        for k in range(n + 1):
            t = (math.pi / 2) * k / n
            pos = C - d2 * R * math.cos(t) + d1 * R * math.sin(t)
            nn = d2 * math.cos(t) - d1 * math.sin(t)
            rings.append(rect_ring(pos, nn, b, sn, sb))
        self.loft(rings)
        return P - d1 * R, P + d2 * R, math.pi / 2 * R


# =============================================================================
# 3. MATERIALS
# =============================================================================
def make_material(name, rgb, rough=0.5, metal=0.0, spec=0.4, emit=0.0):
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
                     ("Specular IOR Level", spec), ("Emission Color", (*rgb, 1)), ("Emission Strength", emit)):
        if key in bsdf.inputs:
            bsdf.inputs[key].default_value = val
    m.diffuse_color = (*rgb, 1.0)
    m.roughness, m.metallic = rough, metal
    return m


def build_materials():
    return {
        "SA": make_material("HVAC_SupplyAir_Duct", (0.045, 0.28, 0.78), rough=0.45, metal=0.15),
        "SA_FL": make_material("HVAC_SupplyAir_Flange", (0.025, 0.15, 0.46), rough=0.5, metal=0.2),
        "RA": make_material("HVAC_ReturnAir_Duct", (0.30, 0.60, 0.90), rough=0.45, metal=0.15),
        "RA_FL": make_material("HVAC_ReturnAir_Flange", (0.15, 0.36, 0.62), rough=0.5, metal=0.2),
        "GALV": make_material("HVAC_Galvanised_Steel", (0.62, 0.64, 0.66), rough=0.35, metal=0.6),
        "ACT": make_material("HVAC_Actuator_Control", (0.10, 0.11, 0.12), rough=0.6),
        "FIRE": make_material("HVAC_FireDamper_Link", (0.72, 0.07, 0.05), rough=0.5),
        "DIFF": make_material("HVAC_Diffuser_White", (0.90, 0.90, 0.88), rough=0.4),
        "SUP": make_material("HVAC_Support_Steel", (0.20, 0.21, 0.23), rough=0.5, metal=0.5),
        "AHU": make_material("HVAC_AHU_Casing", (0.80, 0.82, 0.84), rough=0.4, metal=0.3),
        "AHU_FR": make_material("HVAC_AHU_Frame", (0.34, 0.38, 0.43), rough=0.45, metal=0.5),
        "LOUV": make_material("HVAC_Louvre", (0.48, 0.50, 0.53), rough=0.5, metal=0.4),
        "TAG": make_material("HVAC_Tag_Text", (0.08, 0.10, 0.14), rough=0.6),
        "CLASH": make_material("HVAC_Clash_Marker", (1.0, 0.05, 0.02), rough=0.5, emit=2.0),
    }


# =============================================================================
# 4. STAGE-1 DATA, CLEAN-UP, COLLECTIONS
# =============================================================================
class Site:
    """Building geometry read from HBC_DesignData.json (west-wing coordinates;
    the east wing is the mirror image about the building centre line)."""

    def __init__(self, D):
        self.D = D
        self.gx = sorted(D["grid"]["x"].values())
        self.gy = sorted(D["grid"]["y"].values())
        self.bay = D["grid"]["bay"]
        self.bx, self.by = self.gx[-1], self.gy[-1]
        self.levels = D["levels"]
        self.occ = [i for i, lv in enumerate(self.levels) if lv["occupied"]]
        self.slab_t = D["structure"]["slab_t"]
        self.beam_w, self.beam_d = D["structure"]["beam"]
        self.edge = D["slab_edge_offset"]
        self.roof = D["roof"]["elevation"]
        sh = {x["id"]: x for x in D["shafts"]}
        self.hv = sh["HVAC-W"]["bbox_xy"]                  # core supply shaft (west)
        self.rsw = sh["MS-SW"]["bbox_xy"]                  # wing-tip riser (south-west)
        self.core = D["core"]["outer_bbox_xy"]
        self.wing = D["footprint_grid_rects"]["west_wing"]
        self.link = D["footprint_grid_rects"]["link"]
        # --- distribution layout derived from the grid (west wing) ---
        self.x_wsm = self.gx[0] + self.bay / 2             # west supply main
        self.x_rm = self.gx[1] + 1.2                       # return main
        self.x_esm = self.gx[2] - 3.4                      # east supply main
        self.x_rj = (self.rsw[0] + self.rsw[1]) / 2        # return riser / jog line
        self.y_x = (self.hv[2] + self.hv[3]) / 2           # cross-main axis
        self.x_sr = self.hv[0] + 1.15                      # supply riser centre (re-set from its size)
        self.y_rr = self.rsw[2] + 0.90                     # return riser centre (south)
        self.y_jog = self.gy[1] + 0.60                     # return jog line (south)
        self.n_bays = len(self.gy) - 1

    def lv(self, i):
        z, zn = self.levels[i]["elevation"], self.levels[i + 1]["elevation"]
        bs = zn - self.beam_d
        return {"i": i, "code": self.levels[i]["code"], "z": z, "zn": zn, "bs": bs,
                "ss": zn - self.slab_t, "zc": bs - 0.04 - MAIN_H / 2, "ceil": bs - 0.40}

    def rod_top(self, x, y, L):
        """Hanger rods stop at a beam soffit if under a beam, else at the slab soffit."""
        hw = self.beam_w / 2 + 0.05
        under = any(abs(x - g) < hw for g in self.gx) or any(abs(y - g) < hw for g in self.gy)
        return (L["bs"] if under else L["ss"]) - 0.002


def load_design():
    if STAGE1_ROOT not in bpy.data.collections:
        raise RuntimeError("Stage 1 model not found: open HORIZON_BC_STAGE_01.blend first.")
    txt = bpy.data.texts.get(DESIGN_TEXT)
    if txt is None:
        raise RuntimeError(f"Text block {DESIGN_TEXT} missing - re-run the Stage 1 script.")
    return json.loads(txt.as_string())


def stage1_snapshot():
    """Geometry fingerprint of every Stage-1 object (for the integrity check)."""
    snap = {}
    for ob in bpy.data.collections[STAGE1_ROOT].all_objects:
        key = [ob.type, tuple(round(c, 5) for c in ob.matrix_world.translation)]
        if ob.type == "MESH":
            me = ob.data
            co = [0.0] * (len(me.vertices) * 3)
            me.vertices.foreach_get("co", co)
            key += [len(me.vertices), len(me.polygons), round(sum(co), 4)]
        snap[ob.name] = tuple(key)
    return snap


def remove_stage2():
    root = bpy.data.collections.get(HVAC_ROOT)
    victims = [ob for ob in bpy.data.objects if ob.get("HBC_Stage") == 2]
    if root:
        victims += list(root.all_objects)
    if victims:
        bpy.data.batch_remove(list(set(victims)))
    if root:
        for c in list(root.children_recursive) + [root]:
            bpy.data.collections.remove(c)
    for name in OUT_TEXTS:
        if name in bpy.data.texts:
            bpy.data.texts.remove(bpy.data.texts[name])
    for store in (bpy.data.meshes, bpy.data.curves, bpy.data.cameras):
        orphans = [d for d in store if d.users == 0]
        if orphans:
            bpy.data.batch_remove(orphans)


def build_collections(site):
    def new(name, parent):
        c = bpy.data.collections.new(name)
        parent.children.link(c)
        return c
    root = new(HVAC_ROOT, bpy.context.scene.collection)
    root["BIM_Stage"] = "2 - HVAC"
    C = {"ROOT": root, "ROOF": new("HVAC_00_ROOF_PLANT", root), "RISER": new("HVAC_01_RISERS", root)}
    for i in site.occ:
        code = site.levels[i]["code"]
        lc = new(f"HVAC_{code}", root)
        for sub in ("SUPPLY_AIR", "RETURN_AIR", "TERMINALS", "SUPPORTS"):
            C[f"{code}_{sub}"] = new(f"HVAC_{code}_{sub}", lc)
    C["CLASH"] = new("HVAC_90_CLASH_MARKERS", root)
    C["VIEW"] = new("HVAC_99_VIEWS", root)
    return C


# =============================================================================
# 5. ELEMENT REGISTRY (objects + metadata for animated CAD drawings)
# =============================================================================
def make_obj(name, acc, mats, coll):
    xs = [p[0] for p in acc.v]; ys = [p[1] for p in acc.v]; zs = [p[2] for p in acc.v]
    org = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, min(zs))
    me = bpy.data.meshes.new(name)
    me.from_pydata([(p[0] - org[0], p[1] - org[1], p[2] - org[2]) for p in acc.v], [], acc.f)
    me.polygons.foreach_set("material_index", acc.m)
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(me)
    bm.free()
    me.update()
    for m in mats:
        me.materials.append(m)
    ob = bpy.data.objects.new(name, me)
    ob.location = org
    coll.objects.link(ob)
    ob["HBC_Stage"] = 2
    return ob


class Registry:
    def __init__(self, M, C):
        self.M, self.C = M, C
        self.seq = 0
        self.elements = []          # metadata dicts in draw order
        self.objects = []           # (object, metadata)
        self.supports = defaultdict(Acc)
        self.support_counts = defaultdict(int)
        self.rod_length = 0.0
        self.riser_tee = {}         # (system, wing[tip], level index) -> (face, tee id)
        self.notes = []             # coordination notes found while routing

    def add(self, acc, mats, cls, etype, symbol, system, level, wing, coll, network,
            size="", flow=0.0, length=0.0, path=(), up=None, extra=None, area=0.0):
        if not acc.f:
            return up
        self.seq += 1
        eid = f"{system}-{wing}-{level}-{self.seq:05d}"
        meta = {"id": eid, "draw_order": self.seq, "class": cls, "type": etype, "plan_symbol": symbol,
                "system": SYS_NAME.get(system, system), "level": level, "wing": wing,
                "network": network, "size": size, "flow_ls": round(flow * 1000, 1),
                "length_m": round(length, 3), "sheet_area_m2": round(area, 3), "parent": up,
                "path": [[round(c, 3) for c in p] for p in path]}
        if extra:
            meta.update(extra)
        ob = make_obj(f"HVAC_{etype.replace(' ', '')}_{eid}", acc, mats, coll)
        for k, v in meta.items():
            if k == "path":
                ob["HVAC_Path"] = json.dumps(meta["path"])
            elif v is not None:
                ob["HVAC_" + k] = v
        self.elements.append(meta)
        self.objects.append((ob, meta))
        return eid

    def hanger(self, key, x, y, z_duct_bottom, across, along_x, L, site, rods=2):
        """Trapeze hanger: 2 threaded rods (M10) + 41x41 channel under the duct."""
        acc = self.supports[key]
        half = across / 2 + 0.06
        z0 = z_duct_bottom - 0.045
        pts = [(x, y - half), (x, y + half)] if along_x else [(x - half, y), (x + half, y)]
        if along_x:
            acc.box(x - 0.0205, x + 0.0205, y - half - 0.04, y + half + 0.04, z0, z0 + 0.041)
        else:
            acc.box(x - half - 0.04, x + half + 0.04, y - 0.0205, y + 0.0205, z0, z0 + 0.041)
        for px, py in pts:
            top = site.rod_top(px, py, L)
            acc.box(px - 0.006, px + 0.006, py - 0.006, py + 0.006, z0 - 0.02, top)
            acc.box(px - 0.04, px + 0.04, py - 0.04, py + 0.04, top - 0.008, top)     # anchor plate
            acc.box(px - 0.012, px + 0.012, py - 0.012, py + 0.012, z0 - 0.02, z0)    # nut + washer
            self.rod_length += top - z0
        self.support_counts[key] += 1


# =============================================================================
# 6. COMPONENT LIBRARY
# =============================================================================
class Net:
    """Drawing context for one network: system, level, wing and mirroring."""

    def __init__(self, reg, site, system, wing, L, network, coll_key, sup_key):
        self.reg, self.site, self.system, self.wing, self.L = reg, site, system, wing, L
        self.network, self.sup_key = network, sup_key
        self.coll = reg.C[coll_key]
        self.level = L["code"] if L else "RF"
        self.sx = 1.0 if wing == "W" else -1.0
        self.mats = [reg.M[system], reg.M[system + "_FL"]]

    def P(self, x, y, z):
        return Vector((x if self.wing == "W" else self.site.bx - x, y, z))

    def add(self, acc, cls, etype, symbol, mats=None, coll=None, **kw):
        return self.reg.add(acc, mats or self.mats, cls, etype, symbol, self.system, self.level,
                            self.wing, coll or self.coll, self.network, **kw)


def _flange_stations(length, step, avoid):
    n = max(1, math.ceil(length / step - 1e-9))
    st = [length * k / n for k in range(n + 1)]
    out = []
    for s in st:
        for a0, a1 in avoid:
            if a0 - 0.03 < s < a1 + 0.03:
                s = a0 - 0.06 if s - a0 < a1 - s else a1 + 0.06
        out.append(min(max(s, 0.0), length))
    return out


def rect_duct(net, p0, p1, W, H, flow, up, hang=True, clear=(), avoid=(), etype="Rectangular Duct",
              sleepers=None):
    """Straight flanged duct. hang: trapeze hangers (floors); sleepers: roof
    supports up to this distance along the duct (roof ductwork)."""
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    if L < 0.02:
        return up
    d = (p1 - p0).normalized()
    acc = Acc()
    acc.rect_run(p0, p1, W, H)
    acc.mi = 1
    avoid_s = [(min((Vector(a) - p0).dot(d), (Vector(b) - p0).dot(d)),
                max((Vector(a) - p0).dot(d), (Vector(b) - p0).dot(d))) for a, b in avoid]
    fst = _flange_stations(L, JOINT_RECT, avoid_s)
    for s in fst:
        acc.flange(p0 + d * s, d, W, H)
    if hang and abs(d.z) < 0.5 and net.L:
        clear_s = [(Vector(c) - p0).dot(d) for c in clear] + [a for a, b in avoid_s] + [b for a, b in avoid_s]
        s = 0.45
        while s < L - 0.45:
            sh = s + (0.12 if any(abs(s - f) < 0.08 for f in fst) else 0.0)     # keep off flanges
            if all(abs(sh - c) > 0.40 for c in clear_s):
                c = p0 + d * sh
                net.reg.hanger(net.sup_key, c.x, c.y, c.z - H / 2, W, abs(d.x) > 0.5, net.L, net.site)
            s += HANGER_SPACING
    if sleepers is not None and abs(d.z) < 0.5:
        s_lim, s = min(L, sleepers) - 0.40, 0.60
        while s < s_lim:
            sh = s + (0.15 if any(abs(s - f) < 0.10 for f in fst) else 0.0)
            if sh < s_lim and not any(a - 0.30 < sh < b + 0.30 for a, b in avoid_s):
                roof_sleeper(net, p0 + d * sh, d, W, p0.z - H / 2)
            s += 2.50
    size = f"{round(W * 1000)}x{round(H * 1000)}"
    vel = flow / (W * H) if flow else 0.0
    return net.add(acc, "Duct", etype, "DUCT_RECT", size=size, flow=flow, length=L, path=(p0, p1), up=up,
                   area=2 * (W + H) * L, extra={"velocity_ms": round(vel, 2)})


def elbow(net, P, d1, d2, R, W, H, flow, up):
    acc = Acc()
    a, b, arc = acc.elbow(P, d1, d2, R, W, H)
    acc.mi = 1
    acc.flange(a, d1, *((W, H) if abs(Vector(d1).z) < 0.5 else _vsec(d2, W, H)))
    acc.flange(b, d2, *((W, H) if abs(Vector(d2).z) < 0.5 else _vsec(d1, W, H)))
    return net.add(acc, "Duct Fitting", "Elbow 90", "ELBOW", size=f"{round(W*1000)}x{round(H*1000)} R{round(R*1000)}",
                   flow=flow, length=arc, path=(a, P, b), up=up, area=2 * (W + H) * arc), a, b


def _vsec(d_h, W, H):
    """(X, Y) section of the vertical leg of an elbow whose horizontal leg runs along d_h."""
    return (H, W) if abs(Vector(d_h).x) > 0.5 else (W, H)


def reducer(net, p0, p1, s0, s1, flow, up):
    p0, p1 = Vector(p0), Vector(p1)
    d = (p1 - p0).normalized()
    acc = Acc()
    acc.rect_taper(p0, p1, s0, s1)
    acc.mi = 1
    acc.flange(p0, d, *s0)
    acc.flange(p1, d, *s1)
    L = (p1 - p0).length
    per = (s0[0] + s0[1] + s1[0] + s1[1])
    return net.add(acc, "Duct Fitting", "Reducer", "REDUCER",
                   size=f"{round(s0[0]*1000)}x{round(s0[1]*1000)}>{round(s1[0]*1000)}x{round(s1[1]*1000)}",
                   flow=flow, length=L, path=(p0, p1), up=up, area=per * L)


def junction(net, c, sx, sy, sz, collars, etype, flow, up, size=""):
    """Tee / cross body: box + flanged collars. collars: [(direction, W, H, z_centre|None)]."""
    c = Vector(c)
    acc = Acc()
    acc.cbox(c, sx, sy, sz)
    acc.mi = 1
    for d, W, H, zc in collars:
        d = Vector(d)
        half = abs(d.x) * sx / 2 + abs(d.y) * sy / 2 + abs(d.z) * sz / 2
        fc = c + d * half
        if zc is not None:
            fc.z = zc
        acc.flange(fc, d, W, H)
    return net.add(acc, "Duct Fitting", etype, etype.upper().replace(" ", "_"), size=size, flow=flow,
                   path=(c,), up=up)


def end_cap(net, c, d, W, H, up):
    acc = Acc()
    acc.mi = 1
    acc.rect_run(Vector(c), Vector(c) + Vector(d) * 0.03, W + 2 * FL_O, H + 2 * FL_O)
    return net.add(acc, "Duct Fitting", "End Cap", "END_CAP", size=f"{round(W*1000)}x{round(H*1000)}",
                   path=(c,), up=up)


def round_duct(net, p0, p1, dia, flow, up, hang=True, etype="Spiral Round Duct"):
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    if L < 0.02:
        return up
    d = (p1 - p0).normalized()
    acc = Acc()
    acc.cyl(p0, p1, dia / 2)
    acc.mi = 1
    for s in _flange_stations(L, JOINT_ROUND, ()):
        a = p0 + d * max(0.0, min(L - 0.04, s - 0.02))
        acc.tube(a, a + d * 0.04, dia / 2 + 0.001, dia / 2 + 0.008)
    if hang and net.L and L > 0.9:
        sm = L / 2 + (0.15 if any(abs(L / 2 - f) < 0.06 for f in _flange_stations(L, JOINT_ROUND, ())) else 0)
        c = p0 + d * sm
        key = net.sup_key
        sup = net.reg.supports[key]
        top = net.site.rod_top(c.x, c.y, net.L)
        sup.box(c.x - 0.006, c.x + 0.006, c.y - 0.006, c.y + 0.006, c.z + dia / 2 + 0.004, top)
        sup.tube(c - d * 0.015, c + d * 0.015, dia / 2 + 0.002, dia / 2 + 0.004)    # strap band
        net.reg.rod_length += top - (c.z + dia / 2)
        net.reg.support_counts[key] += 1
    vel = flow / (math.pi * dia * dia / 4) if flow else 0.0
    return net.add(acc, "Duct", etype, "DUCT_ROUND", size=f"D{round(dia*1000)}", flow=flow, length=L,
                   path=(p0, p1), up=up, area=math.pi * dia * L, extra={"velocity_ms": round(vel, 2)})


def volume_damper(net, p0, d, dia, flow, up, collar=True):
    """Spin-in collar + round volume control damper (length 0.33 m)."""
    p0, d = Vector(p0), Vector(d)
    acc = Acc()
    acc.mi = 1
    if collar:
        acc.cyl(p0, p0 + d * 0.08, dia / 2 + 0.015)
    acc.mi = 0
    acc.cyl(p0 + d * 0.08, p0 + d * 0.33, dia / 2)
    m = p0 + d * 0.205
    acc.mi = 2
    acc.cbox(m + Vector((0, 0, dia / 2 + 0.03)), 0.10 if abs(d.x) < 0.5 else 0.04,
             0.10 if abs(d.y) < 0.5 else 0.04, 0.05)                              # quadrant handle
    eid = net.add(acc, "Duct Accessory", "Volume Control Damper", "DAMPER_VCD",
                  mats=net.mats[:1] + [net.reg.M["GALV"], net.reg.M["ACT"]],
                  size=f"D{round(dia*1000)}", flow=flow, length=0.33, path=(p0, p0 + d * 0.33), up=up)
    return eid, p0 + d * 0.33


def fire_damper(net, c, d, W, H, flow, up):
    c, d = Vector(c), Vector(d)
    u, v = frame(d)
    acc = Acc()
    acc.rect_run(c - d * 0.175, c + d * 0.175, W + 0.08, H + 0.08)
    acc.mi = 1
    acc.cbox(c + u * (W / 2 + 0.10) , 0.16, 0.16, 0.18)                          # fusible link / actuator
    return net.add(acc, "Duct Accessory", "Fire Damper", "DAMPER_FIRE",
                   mats=[net.reg.M["GALV"], net.reg.M["FIRE"]], size=f"{round(W*1000)}x{round(H*1000)}",
                   flow=flow, length=0.35, path=(c - d * 0.175, c + d * 0.175), up=up,
                   extra={"fire_rating": "EI 120"})


def vav_unit(net, p_in, d, lane_y, zc, q, dia_in, dia_out, up):
    """Pressure-independent VAV box with control enclosure and 2-way discharge plenum."""
    p_in, d = Vector(p_in), Vector(d)
    acc = Acc()
    acc.cyl(p_in, p_in + d * 0.15, dia_in / 2)                               # inlet spigot
    b0, b1 = p_in + d * 0.15, p_in + d * 1.05
    acc.box(min(b0.x, b1.x), max(b0.x, b1.x), lane_y - 0.225, lane_y + 0.225, zc - 0.15, zc + 0.15)
    p0, p1 = b1, b1 + d * 0.50                                                 # discharge plenum
    acc.box(min(p0.x, p1.x), max(p0.x, p1.x), lane_y - 0.35, lane_y + 0.35, zc - 0.15, zc + 0.15)
    pc = (p0 + p1) / 2
    for s in (-1, 1):
        a = Vector((pc.x, lane_y + s * 0.35, zc))
        acc.cyl(a, a + Vector((0, s * 0.08, 0)), dia_out / 2)
    acc.mi = 1
    mid = (b0 + b1) / 2
    acc.box(mid.x - 0.16, mid.x + 0.16, lane_y + 0.225, lane_y + 0.33, zc - 0.11, zc + 0.11)   # controller
    eid = net.add(acc, "Terminal Unit", "VAV Box", "VAV",
                  mats=[net.reg.M["GALV"], net.reg.M["ACT"]], coll=net.reg.C[f"{net.level}_TERMINALS"],
                  size=f"Inlet D{round(dia_in*1000)}", flow=q, length=1.55, path=(p_in, p1), up=up,
                  extra={"control": "pressure-independent, DDC"})
    return eid, pc.x


def _square_frames(acc, cx, cy, z0, z1, insets, half=0.30, bar=0.014):
    for ins in insets:
        h = half - ins
        acc.box(cx - h, cx + h, cy - h, cy - h + bar, z0, z1)
        acc.box(cx - h, cx + h, cy + h - bar, cy + h, z0, z1)
        acc.box(cx - h, cx - h + bar, cy - h, cy + h, z0, z1)
        acc.box(cx + h - bar, cx + h, cy - h, cy + h, z0, z1)


def diffuser(net, cx, cy, ceil, zc, entry, dia, q, up, side_entry=True, neck_top=None):
    """600x600 four-way square ceiling diffuser (+ side-entry plenum box)."""
    acc = Acc()
    acc.box(cx - 0.30, cx + 0.30, cy - 0.30, cy + 0.30, ceil - 0.025, ceil)
    _square_frames(acc, cx, cy, ceil - 0.035, ceil - 0.025, (0.06, 0.12, 0.18))
    acc.box(cx - 0.09, cx + 0.09, cy - 0.09, cy + 0.09, ceil - 0.04, ceil - 0.025)
    acc.mi = 1
    if side_entry:
        acc.box(cx - 0.15, cx + 0.15, cy - 0.15, cy + 0.15, ceil, ceil + 0.04)
        acc.box(cx - 0.275, cx + 0.275, cy - 0.275, cy + 0.275, ceil + 0.04, zc + 0.17)
        a = Vector((cx, cy + entry * 0.275, zc))
        acc.cyl(a, a + Vector((0, entry * 0.06, 0)), dia / 2)
    else:
        acc.box(cx - 0.15, cx + 0.15, cy - 0.15, cy + 0.15, ceil, neck_top)
    return net.add(acc, "Air Terminal", "Ceiling Diffuser 4-Way 600x600", "AT_SUPPLY",
                   mats=[net.reg.M["DIFF"], net.reg.M["GALV"]], coll=net.reg.C[f"{net.level}_TERMINALS"],
                   size=f"600x600 neck D{round(dia*1000)}", flow=q, path=((cx, cy, ceil),), up=up)


def return_grille(net, cx, cy, ceil, neck_top, q, up):
    acc = Acc()
    acc.box(cx - 0.30, cx + 0.30, cy - 0.30, cy + 0.30, ceil - 0.025, ceil)
    _square_frames(acc, cx, cy, ceil - 0.035, ceil - 0.025, (0.0,))
    for k in range(1, 11):
        y = cy - 0.30 + k * 0.6 / 11
        acc.box(cx - 0.28, cx + 0.28, y - 0.006, y + 0.006, ceil - 0.04, ceil - 0.025)
    acc.mi = 1
    acc.box(cx - 0.25, cx + 0.25, cy - 0.25, cy + 0.25, ceil, neck_top)
    return net.add(acc, "Air Terminal", "Return Air Grille 600x600", "AT_RETURN",
                   mats=[net.reg.M["DIFF"], net.reg.M["GALV"]], coll=net.reg.C[f"{net.level}_TERMINALS"],
                   size="600x600 egg-crate", flow=q, path=((cx, cy, ceil),), up=up)


# =============================================================================
# 7. FLOOR DISTRIBUTION (per level, per wing)
# =============================================================================
def zone_table(site):
    """VAV zones (west-wing X bounds, rate, feeding main, plenum X)."""
    e, x1 = site.edge, site.wing[1] + site.edge
    return {"WP": (-e, 4.0, RATE_PERIM, "WSM", site.x_wsm - 2.4),
            "WI": (4.0, 8.8, RATE_INT, "WSM", site.x_wsm + 2.7),
            "EI": (8.8, 13.0, RATE_INT, "ESM", site.x_esm - 2.4),
            "EP": (13.0, x1, RATE_PERIM, "ESM", site.x_esm + 2.2)}


def floor_flows(site):
    """Zone airflows computed from the actual floor geometry (identical per floor)."""
    Z = zone_table(site)
    gy, n, e = site.gy, site.n_bays, site.edge
    lanes = []
    for j in range(n):
        yb, yt = gy[j], gy[j + 1]
        if yb < site.y_x < yt:
            lane = yt - 2.4
            rows = (lane - 1.3, lane + 1.3)
        else:
            lane = (yb + yt) / 2
            rows = (lane - 2.1, lane + 2.1)
        y0, y1 = yb - (e if j == 0 else 0), yt + (e if j == n - 1 else 0)
        types = ["WP", "WI"] + ([] if j in (0, n - 1) else ["EI", "EP"])
        zones = {t: round((Z[t][1] - Z[t][0]) * (y1 - y0) * Z[t][2] / 5) * 5 / 1000 for t in types}
        lanes.append({"j": j, "lane": lane, "rows": rows, "zones": zones})
    lob_w = site.core[0] - (site.link[0] + e)
    lob_l = site.link[3] - site.link[2] + 2 * e
    q_lobby_each = round(lob_w * lob_l * RATE_INT / 2 / 5) * 5 / 1000
    F = {"lanes": lanes, "q_lobby_each": q_lobby_each, "zones": Z}
    for main, types in (("WSM", ("WP", "WI")), ("ESM", ("EI", "EP"))):
        for half, sel in (("S", lambda l: l["lane"] < site.y_x), ("N", lambda l: l["lane"] > site.y_x)):
            F[f"{main}-{half}"] = sum(l["zones"].get(t, 0) for l in lanes if sel(l) for t in types)
    F["floor"] = F["WSM-S"] + F["WSM-N"] + F["ESM-S"] + F["ESM-N"] + 2 * q_lobby_each
    F["return"] = RA_FRACTION * F["floor"]
    return F


def main_run(net, x, y_start, sgn, stations, H, zc, up, end_y=None):
    """Main duct along Y from y_start in direction sgn. stations = [(y, q_drop, fn)]
    sorted outward; fn(net, y, W, up_id) adds the take-off. Sizes shrink after each
    take-off with concentric reducers. Returns the last element id."""
    rem = sum(q for _, q, _ in stations)
    W = rect_width(rem, H, w_max=1.10)
    y, prev = y_start, up
    for k, (ys, q, fn) in enumerate(stations):
        last = k == len(stations) - 1
        y_end = (end_y if (last and end_y is not None) else ys + sgn * 0.45) if last else ys + sgn * 0.35
        rid = rect_duct(net, net.P(x, y, zc), net.P(x, y_end, zc), W, H, rem, prev,
                        clear=[net.P(x, ys, zc)],
                        avoid=[(net.P(x, ys - 0.25, zc), net.P(x, ys + 0.25, zc))])
        fn(net, ys, W, rid)
        rem -= q
        prev, y = rid, y_end
        if last:
            prev = end_cap(net, net.P(x, y_end, zc), (0, sgn, 0), W, H, prev)
        else:
            W2 = rect_width(rem, H, w_max=1.10)
            if abs(W2 - W) > 1e-6:
                prev = reducer(net, net.P(x, y, zc), net.P(x, y + sgn * 0.40, zc), (W, H), (W2, H), rem, prev)
                y += sgn * 0.40
            W = W2
    return prev


def vav_branch(net, xface, side, lane_y, px, rows, q, L, up):
    """Main take-off -> VCD -> round branch -> VAV -> 2 round ducts -> 2 diffusers."""
    zc, ceil = L["zc"], L["ceil"]
    d = Vector((side * net.sx, 0, 0))
    dia_in, dia_out = round_dia(q * 1000), round_dia(q * 500)
    vcd, p1 = volume_damper(net, net.P(xface, lane_y, zc), d, dia_in, q, up)
    x_in = px - side * 1.30
    rid = round_duct(net, p1, net.P(x_in, lane_y, zc), dia_in, q, vcd, hang=False)
    vid, pcx = vav_unit(net, net.P(x_in, lane_y, zc), d, lane_y, zc, q, dia_in, dia_out, rid)
    for xb in (x_in + side * 0.35, x_in + side * 0.95):                       # VAV trapezes
        xw = net.P(xb, lane_y, zc).x
        net.reg.hanger(net.sup_key, xw, lane_y, zc - 0.15, 0.45, True, L, net.site)
    for yr in rows:
        s = 1 if yr > lane_y else -1
        sid = round_duct(net, Vector((pcx, lane_y + s * 0.43, zc)), Vector((pcx, yr - s * 0.335, zc)),
                         dia_out, q / 2, vid)
        diffuser(net, pcx, yr, ceil, zc, -s, dia_out, q / 2, sid)


def supply_stations(site, F, main, half, L):
    types = ("WP", "WI") if main == "WSM" else ("EI", "EP")
    xm = site.x_wsm if main == "WSM" else site.x_esm
    sel = [l for l in F["lanes"] if any(t in l["zones"] for t in types)
           and ((l["lane"] < site.y_x) if half == "S" else (l["lane"] > site.y_x))]
    sel.sort(key=lambda l: l["lane"], reverse=(half == "S"))

    def make(l):
        def fn(net, ys, W, up):
            for t in types:
                if t in l["zones"]:
                    px = F["zones"][t][4]
                    side = 1 if px > xm else -1
                    vav_branch(net, xm + side * W / 2, side, ys, px, l["rows"], l["zones"][t], L, up)
        return fn
    return [(l["lane"], sum(l["zones"].get(t, 0) for t in types), make(l)) for l in sel]


def build_floor_supply(reg, site, F, i, wing):
    L = site.lv(i)
    code, zc, ceil, H = L["code"], L["zc"], L["ceil"], MAIN_H
    net = Net(reg, site, "SA", wing, L, f"SA-{wing}-{code}", f"{code}_SUPPLY_AIR", f"{code}_SUP_{wing}")
    P, sx, y = net.P, net.sx, site.y_x
    QA, QB = F["floor"], F["WSM-S"] + F["WSM-N"]
    WA, WB = rect_width(QA, H, w_max=1.10), rect_width(QB, H, w_max=1.10)
    Wm = {k: rect_width(F[k], H) for k in ("WSM-S", "WSM-N", "ESM-S", "ESM-N")}
    x_face, up = reg.riser_tee[("SA", wing, i)]
    x_fd = site.core[0] - 0.30
    wall = [(P(site.core[0], y, zc), P(site.core[0] + 0.30, y, zc))]
    a1 = rect_duct(net, P(x_face, y, zc), P(x_fd + 0.175, y, zc), WA, H, QA, up, hang=False, avoid=wall)
    fd = fire_damper(net, P(x_fd, y, zc), (-sx, 0, 0), WA, H, QA, a1)
    bx, by_ = max(Wm["ESM-S"], Wm["ESM-N"]) + 0.30, WA + 0.30
    lob = [site.link[0] + site.edge + 2.4, site.core[0] - 2.45]
    a2 = rect_duct(net, P(x_fd - 0.175, y, zc), P(site.x_esm + bx / 2, y, zc), WA, H, QA, fd,
                   clear=[P(x, y, zc) for x in lob])
    q_l = F["q_lobby_each"]
    for x in lob:
        diffuser(net, P(x, y, zc).x, y, ceil, zc, 0, round_dia(q_l * 1000), q_l, a2,
                 side_entry=False, neck_top=zc - H / 2)
    cr = junction(net, P(site.x_esm, y, zc), bx, by_, H,
                  [((sx, 0, 0), WA, H, None), ((-sx, 0, 0), WB, H, None),
                   ((0, 1, 0), Wm["ESM-N"], H, None), ((0, -1, 0), Wm["ESM-S"], H, None)],
                  "Cross", QA, a2, size=f"{round(WA*1000)}x{round(H*1000)} 4-way")
    tx, ty = max(Wm["WSM-S"], Wm["WSM-N"]) + 0.20, WB + 0.30
    b = rect_duct(net, P(site.x_esm - bx / 2, y, zc), P(site.x_wsm + tx / 2, y, zc), WB, H, QB, cr)
    tee = junction(net, P(site.x_wsm, y, zc), tx, ty, H,
                   [((sx, 0, 0), WB, H, None), ((0, 1, 0), Wm["WSM-N"], H, None),
                    ((0, -1, 0), Wm["WSM-S"], H, None)],
                   "Tee", QB, b, size=f"{round(WB*1000)}x{round(H*1000)} bullhead")
    for main, xm, start, hw in (("ESM", site.x_esm, cr, by_ / 2), ("WSM", site.x_wsm, tee, ty / 2)):
        for half, sgn in (("S", -1), ("N", 1)):
            st = supply_stations(site, F, main, half, L)
            if st:
                main_run(net, xm, y + sgn * hw, sgn, st, H, zc, start)


def return_layout(site, F):
    """Return-grille positions and flows (per floor, per wing, per wing tip)."""
    WB = rect_width(F["WSM-S"] + F["WSM-N"], MAIN_H, w_max=1.10)
    out, total = {}, 0
    for tip, s in (("S", 1), ("N", -1)):
        yj = site.y_jog if s == 1 else site.by - site.y_jog
        end_y = site.y_x - s * (WB / 2 + 0.35)
        lo, hi = sorted((yj + s * 0.6, end_y))
        ys = [g + k for g in site.gy[:-1] for k in (2.1, 6.3)]
        grilles = sorted([v for v in ys if lo + 0.6 <= v <= hi - 0.6], reverse=(s == -1))
        out[tip] = {"s": s, "yj": yj, "end_y": end_y, "grilles": grilles}
        total += len(grilles)
    for tip in out:                         # return split equally between the two tip risers
        o = out[tip]
        o["q"] = F["return"] / 2
        o["q_g"] = o["q"] / len(o["grilles"])
        o["W"] = rect_width(o["q"], MAIN_H)
        o["R"] = max(0.45, o["W"])
    return out


def build_floor_return(reg, site, F, RL, i, wing):
    L = site.lv(i)
    code, zc, ceil, H = L["code"], L["zc"], L["ceil"], MAIN_H
    for tip, o in RL.items():
        s, W, R, q = o["s"], o["W"], o["R"], o["q"]
        net = Net(reg, site, "RA", wing, L, f"RA-{wing}{tip}-{code}", f"{code}_RETURN_AIR", f"{code}_SUP_{wing}")
        P, sx = net.P, net.sx
        x_rj, x_rm, yj = site.x_rj, site.x_rm, o["yj"]
        yr = site.y_rr if s == 1 else site.by - site.y_rr
        wall_in = site.rsw[3] if s == 1 else site.by - site.rsw[3]
        y_fd = wall_in + s * 0.50
        up = reg.riser_tee[("RA", wing + tip, i)][1]
        wall = [(P(x_rj, wall_in, zc), P(x_rj, wall_in + s * 0.20, zc))]
        r1 = rect_duct(net, P(x_rj, yr + s * RR_D / 2, zc), P(x_rj, y_fd - s * 0.175, zc), W, H, q, up,
                       hang=False, avoid=wall)
        fd = fire_damper(net, P(x_rj, y_fd, zc), (0, s, 0), W, H, q, r1)
        r2 = rect_duct(net, P(x_rj, y_fd + s * 0.175, zc), P(x_rj, yj - s * R, zc), W, H, q, fd)
        e1, _, b1 = elbow(net, P(x_rj, yj, zc), (0, s, 0), (-sx, 0, 0), R, W, H, q, r2)
        r3 = rect_duct(net, b1, P(x_rm + R, yj, zc), W, H, q, e1)
        e2, _, _ = elbow(net, P(x_rm, yj, zc), (-sx, 0, 0), (0, s, 0), R, W, H, q, r3)

        def grille_fn(n, ys, Wd, up_id, q_g=o["q_g"]):
            return_grille(n, n.P(x_rm, ys, zc).x, ys, ceil, zc - H / 2, q_g, up_id)
        st = [(g, o["q_g"], grille_fn) for g in o["grilles"]]
        main_run(net, x_rm, yj + s * R, s, st, H, zc, e2, end_y=o["end_y"])


# =============================================================================
# 8. RISERS, ROOF DUCTWORK AND AIR HANDLING UNITS
# =============================================================================
def pbox(acc, net, x0, x1, y0, y1, z0, z1):
    a, b = net.P(x0, y0, z0), net.P(x1, y1, z1)
    acc.box(a.x, b.x, a.y, b.y, a.z, b.z)


def roof_sleeper(net, c, d, W, z_bot, key="ROOF_SUP"):
    """Roof duct support: two posts on base plates + cross member under the duct."""
    c, d = Vector(c), Vector(d).normalized()
    u = Vector((-d.y, d.x, 0))
    acc, roof = net.reg.supports[key], net.site.roof
    for k in (-1, 1):
        q = c + u * k * (W / 2 + 0.08)
        acc.box(q.x - 0.03, q.x + 0.03, q.y - 0.03, q.y + 0.03, roof + 0.04, z_bot - 0.05)
        acc.box(q.x - 0.13, q.x + 0.13, q.y - 0.13, q.y + 0.13, roof + 0.003, roof + 0.04)
    a, b = c - u * (W / 2 + 0.15), c + u * (W / 2 + 0.15)
    acc.box(min(a.x, b.x) - 0.03, max(a.x, b.x) + 0.03, min(a.y, b.y) - 0.03, max(a.y, b.y) + 0.03,
            z_bot - 0.05, z_bot - 0.002)
    net.reg.support_counts[key] += 1


def riser(net, x, y, D, z_from, sec_from, q1, tee_dir, branch_W, up, key, shaft):
    """Vertical riser drawn top-down: transition, straight sections, one floor
    tee per occupied level (sized for the flow above it) with reducers below,
    end cap. Registers the tees for the floor networks. shaft = clear (x0,x1,y0,y1)."""
    reg, site = net.reg, net.site
    n = len(site.occ)
    Wk = lambda k: rect_width(k * q1, D, riser=True)
    slabs = [site.levels[k]["elevation"] for k in range(1, len(site.levels))]
    z_t = z_from - 0.6
    net.level = "RF"
    prev = reducer(net, net.P(x, y, z_from), net.P(x, y, z_t), sec_from, (Wk(n), D), n * q1, up)
    along_x = abs(tee_dir[0]) > 0.5
    for i in reversed(site.occ):
        net.level = site.levels[i]["code"]
        zc, Wb = site.lv(i)["zc"], Wk(i + 1)
        z_b = zc + 0.25
        avoid = [(net.P(x, y, zl + 0.12), net.P(x, y, zl - 0.15)) for zl in slabs if z_b < zl < z_t]
        prev = rect_duct(net, net.P(x, y, z_t), net.P(x, y, z_b), Wb, D, (i + 1) * q1, prev, hang=False,
                         avoid=avoid)
        bx = Wb if along_x else max(Wb, branch_W + 0.10)
        by = max(D, branch_W + 0.10) if along_x else D
        coll = [((0, 0, 1), Wb, D, None), (tee_dir, branch_W, MAIN_H, None)]
        if i > 0:
            coll.append(((0, 0, -1), Wb, D, None))
        prev = junction(net, net.P(x, y, zc), bx, by, 0.50, coll, "Riser Tee", (i + 1) * q1, prev,
                        size=f"{round(Wb*1000)}x{round(D*1000)} / branch {round(branch_W*1000)}x{round(MAIN_H*1000)}")
        reg.riser_tee[key + (i,)] = (x - bx / 2, prev)
        if i == 0:
            end_cap(net, net.P(x, y, zc - 0.25), (0, 0, -1), Wb, D, prev)
        else:
            W2 = Wk(i)
            z_t = zc - 0.25
            if abs(W2 - Wb) > 1e-6:
                prev = reducer(net, net.P(x, y, z_t), net.P(x, y, z_t - 0.40), (Wb, D), (W2, D), i * q1, prev)
                z_t -= 0.40
    # floor brackets: two steel channels spanning the shaft + clamp angles at every slab
    acc = reg.supports["RISER"]
    for i in site.occ[1:]:
        zl, W = site.levels[i]["elevation"], Wk(i)
        for k in (-1, 1):
            y_in = y + k * (D / 2 + FL_O + 0.01)
            pbox(acc, net, shaft[0], shaft[1], y_in, y_in + k * 0.08, zl - 0.12, zl - 0.04)
        for k in (-1, 1):
            pbox(acc, net, x - W / 2 - 0.05, x + W / 2 + 0.05, y + k * (D / 2 + 0.002),
                 y + k * (D / 2 + FL_O + 0.01), zl - 0.04, zl - 0.005)
        reg.support_counts["RISER"] += 1


def build_ahu(reg, site, wing, q_sa, q_ra, tag):
    net = Net(reg, site, "SA", wing, None, f"AHU-{wing}", "ROOF", "ROOF_SUP")
    M = reg.M
    x0, y0 = site.link[0] + 1.2, site.y_x + 1.7
    x1, y1 = x0 + AHU_W, y0 + AHU_L
    z0, z1 = site.roof + 0.30, site.roof + 0.30 + AHU_H
    acc = Acc()
    pbox(acc, net, x0, x1, y0, y1, z0, z1)                                     # casing
    acc.mi = 1
    for k in range(7):                                                         # section joints
        yy = y0 + k * AHU_L / 6
        pbox(acc, net, x0 - 0.03, x1 + 0.03, yy - 0.04, yy + 0.04, z0 - 0.02, z1 + 0.03)
    pbox(acc, net, x0 - 0.04, x1 + 0.04, y0 - 0.04, y1 + 0.04, z0, z0 + 0.12)  # base rail
    for k in (1, 2, 3, 4):                                                     # access doors
        yy = y0 + (k + 0.5) * AHU_L / 6
        for xf, s in ((x0, -1), (x1, 1)):
            pbox(acc, net, xf, xf + s * 0.025, yy - 0.42, yy + 0.42, z0 + 0.35, z0 + 2.25)
    acc.mi = 2
    for k in (1, 2, 3, 4):
        yy = y0 + (k + 0.5) * AHU_L / 6
        for xf, s in ((x0, -1), (x1, 1)):
            for zz in (z0 + 0.9, z0 + 1.7):
                pbox(acc, net, xf + s * 0.025, xf + s * 0.06, yy + 0.30, yy + 0.36, zz, zz + 0.14)
    acc.mi = 3
    pbox(acc, net, x0 + 0.2, x1 - 0.2, y1, y1 + 0.65, z0 + 0.9, z1 - 0.3)     # outdoor-air hood
    for k in range(9):
        zz = z0 + 1.0 + k * 0.2
        pbox(acc, net, x0 + 0.25, x1 - 0.25, y1 + 0.65, y1 + 0.70, zz, zz + 0.06)
    pbox(acc, net, x0 + 0.4, x1 - 0.4, y1 - 2.2, y1 - 0.4, z1, z1 + 0.7)      # relief hood
    eid = net.add(acc, "Mechanical Equipment", "Air Handling Unit", "AHU",
                  mats=[M["AHU"], M["AHU_FR"], M["ACT"], M["LOUV"]], coll=reg.C["ROOF"],
                  size=f"{AHU_L:.1f} x {AHU_W:.1f} x {AHU_H:.1f} m", flow=q_sa,
                  path=(net.P(x0, y0, z0), net.P(x1, y1, z1)),
                  extra={"system": "Supply Air + Return Air", "tag": tag,
                         "return_flow_ls": round(q_ra * 1000, 1),
                         "supply_flow_m3h": round(q_sa * 3600),
                         "coil_face_velocity_ms": round(q_sa / ((AHU_W - 0.2) * (AHU_H - 0.2)), 2),
                         "sections": "OA hood/mixing, filters ePM1 55% + ePM1 80%, heating & cooling coils, "
                                     "EC fan array, discharge plenum"})
    sup = reg.supports["ROOF_SUP"]                                             # steel dunnage
    for xx in (x0 + 0.30, x1 - 0.30):
        pbox(sup, net, xx - 0.10, xx + 0.10, y0 - 0.20, y1 + 0.20, site.roof + 0.003, z0)
    reg.support_counts["ROOF_SUP"] += 1
    cu = bpy.data.curves.new(f"HVAC_Tag_{tag}", "FONT")
    cu.body = f"{tag}\n{q_sa:.2f} m3/s"
    cu.size, cu.align_x, cu.align_y = 0.42, "CENTER", "CENTER"
    cu.materials.append(M["TAG"])
    t = bpy.data.objects.new(f"HVAC_Tag_{tag}", cu)
    t.location = net.P((x0 + x1) / 2, y0 + 2.6, z1 + 0.01)
    t.rotation_euler = (0, 0, math.radians(45))
    reg.C["ROOF"].objects.link(t)
    t["HBC_Stage"] = 2
    return eid, (x0, x1, y0, y1)


def build_plant_and_risers(reg, site, F, RL, wing, tag):
    n = len(site.occ)
    q_sa, q_ra = n * F["floor"], n * F["return"]
    w_sr = rect_width(q_sa, SR_D, riser=True)
    if w_sr + 2 * FL_O + 0.20 > site.hv[1] - site.hv[0]:
        raise RuntimeError(f"Supply riser {w_sr:.2f} m does not fit shaft HVAC-{wing}")
    site.x_sr = site.hv[0] + 0.10 + FL_O + w_sr / 2
    ahu, (x0, x1, y0, y1) = build_ahu(reg, site, wing, q_sa, q_ra, tag)
    # ---- supply: AHU -> attenuator -> core shaft -> riser --------------------
    net = Net(reg, site, "SA", wing, None, f"SA-{wing}-ROOF", "ROOF", "ROOF_SUP")
    P, sx, S = net.P, net.sx, ROOF_SA
    zs, R, y = site.roof + 1.20, 0.80, site.y_x
    xo = (x0 + x1) / 2
    v_s = q_sa / (S * S)
    if v_s > v_max(q_sa):
        h_req = math.ceil(q_sa / (v_max(q_sa) * S) / 0.05 - 1e-9) * 0.05
        reg.notes.append({
            "item": f"AHU-{wing} supply connection {round(S*1000)}x{round(S*1000)} through the Stage-1 "
                    f"core-wall roof opening HVAC-{wing} (1200x1200)",
            "velocity_ms": round(v_s, 2), "limit_ms": v_max(q_sa),
            "recommendation": f"Stage-1 revision: raise the opening height to {round((h_req + 0.10)*1000)} mm "
                              f"for a {round(S*1000)}x{round(h_req*1000)} duct "
                              f"({q_sa / (S * h_req):.1f} m/s)"})
    r1 = rect_duct(net, P(xo, y0, zs), P(xo, y + R, zs), S, S, q_sa, ahu, hang=False, sleepers=99.0)
    e1, _, b1 = elbow(net, P(xo, y, zs), (0, -1, 0), (sx, 0, 0), R, S, S, q_sa, r1)
    xa = xo + R + 0.4
    r2 = rect_duct(net, b1, P(xa, y, zs), S, S, q_sa, e1, hang=False, sleepers=99.0)
    acc = Acc()
    pa, pb = P(xa, y, zs), P(xa + 1.5, y, zs)
    acc.rect_run(pa, pb, S + 0.16, S + 0.16)
    acc.mi = 1
    for k in range(6):
        acc.flange(pa.lerp(pb, k / 5), (sx, 0, 0), S + 0.16, S + 0.16)
    att = net.add(acc, "Duct Accessory", "Sound Attenuator", "ATTENUATOR",
                  mats=[reg.M["GALV"], reg.M["SA_FL"]], size=f"{round(S*1000)}x{round(S*1000)} L1500",
                  flow=q_sa, length=1.5, path=(pa, pb), up=r2)
    roof_sleeper(net, (pa + pb) / 2, (sx, 0, 0), S + 0.16, zs - (S + 0.16) / 2)
    wall = [(P(site.core[0], y, zs), P(site.core[0] + 0.30, y, zs))]
    r3 = rect_duct(net, pb, P(site.x_sr - R, y, zs), S, S, q_sa, att, hang=False, avoid=wall,
                   sleepers=abs(site.core[0] - 0.30 - net.P(pb.x, 0, 0).x))
    e2, _, b2 = elbow(net, P(site.x_sr, y, zs), (sx, 0, 0), (0, 0, -1), R, S, S, q_sa, r3)
    WA = rect_width(F["floor"], MAIN_H, w_max=1.10)
    riser(Net(reg, site, "SA", wing, None, f"SA-{wing}-RISER", "RISER", "RISER"),
          site.x_sr, y, SR_D, b2.z, _vsec((sx, 0, 0), S, S), F["floor"], (-sx, 0, 0), WA, e2, ("SA", wing),
          site.hv)
    # ---- return: AHU <- junction <- roof ducts <- wing-tip risers ------------
    netr = Net(reg, site, "RA", wing, None, f"RA-{wing}-ROOF", "ROOF", "ROOF_SUP")
    yj, HC, zr = y1 - 1.2, 1.0, site.roof + 0.70
    WC = rect_width(q_ra, HC)
    zc_c = site.roof + 0.40 + HC / 2                    # inlet centred on the AHU return section
    Wt = {tip: rect_width(n * RL[tip]["q"], ROOF_RA_H, w_max=1.30) for tip in RL}
    jx, jy = max(Wt.values()) + 0.30, WC + 0.30
    rc = rect_duct(netr, netr.P(x0, yj, zc_c), netr.P(site.x_rj + jx / 2, yj, zc_c), WC, HC, q_ra, ahu,
                   hang=False, sleepers=99.0)
    jn = junction(netr, netr.P(site.x_rj, yj, zc_c), jx, jy, HC,
                  [((sx, 0, 0), WC, HC, None), ((0, -1, 0), Wt["S"], ROOF_RA_H, zr),
                   ((0, 1, 0), Wt["N"], ROOF_RA_H, zr)], "Tee", q_ra, rc,
                  size=f"{round(WC*1000)}x{round(HC*1000)} converging")
    for tip, o in RL.items():
        s = o["s"]
        yr = site.y_rr if s == 1 else site.by - site.y_rr
        Rr, W, qt = 0.50, Wt[tip], n * o["q"]
        ya = yj - s * jy / 2
        wall_in = site.rsw[3] if s == 1 else site.by - site.rsw[3]
        shaft = (site.rsw[0], site.rsw[1]) + ((site.rsw[2], site.rsw[3]) if s == 1
                                              else (site.by - site.rsw[3], site.by - site.rsw[2]))
        w_rr = rect_width(n * o["q"], RR_D, riser=True)
        if w_rr + 2 * FL_O + 0.20 > shaft[1] - shaft[0]:
            raise RuntimeError(f"Return riser {w_rr:.2f} m does not fit shaft at wing tip {wing}{tip}")
        wall = [(netr.P(site.x_rj, wall_in, zr), netr.P(site.x_rj, wall_in + s * 0.2, zr))]
        rr = rect_duct(netr, netr.P(site.x_rj, ya, zr), netr.P(site.x_rj, yr + s * Rr, zr), W, ROOF_RA_H, qt,
                       jn, hang=False, avoid=wall, sleepers=abs(wall_in + s * 0.6 - ya))
        e, _, b = elbow(netr, netr.P(site.x_rj, yr, zr), (0, -s, 0), (0, 0, -1), Rr, W, ROOF_RA_H, qt, rr)
        riser(Net(reg, site, "RA", wing, None, f"RA-{wing}{tip}-RISER", "RISER", "RISER"),
              site.x_rj, yr, RR_D, b.z, _vsec((0, -s, 0), W, ROOF_RA_H), o["q"], (0, s, 0), o["W"], e,
              ("RA", wing + tip), shaft)


def build_supports(reg):
    """One support object per level and wing (trapeze hangers), plus roof
    supports/dunnage and riser floor brackets. Registered as elements."""
    for key in sorted(reg.supports):
        acc = reg.supports[key]
        if key == "ROOF_SUP":
            coll, lvl, wing, etype = reg.C["ROOF"], "RF", "WE", "Roof Duct Supports & AHU Dunnage"
        elif key == "RISER":
            coll, lvl, wing, etype = reg.C["RISER"], "L02-L06", "WE", "Riser Floor Brackets"
        else:
            lvl, _, wing = key.split("_")
            coll, etype = reg.C[f"{lvl}_SUPPORTS"], "Trapeze Hangers M10 + 41x41 Channel"
        reg.add(acc, [reg.M["SUP"]], "Support", etype, "SUPPORT", "SUP", lvl, wing, coll,
                f"SUP-{wing}-{lvl}", extra={"count": reg.support_counts[key]})


# =============================================================================
# 9. VERIFICATION: CONNECTIVITY, CLASH DETECTION, STAGE-1 INTEGRITY
# =============================================================================
def world_aabb(ob):
    pts = [ob.matrix_world @ Vector(c) for c in ob.bound_box]
    return (min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts),
            max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts))


def aabb_gap(a, b):
    return max(0.0, a[0] - b[3], b[0] - a[3], a[1] - b[4], b[1] - a[4], a[2] - b[5], b[2] - a[5])


def aabb_hit(a, b, m=0.0):
    return all(a[k] - m <= b[k + 3] and b[k] - m <= a[k + 3] for k in range(3))


def world_mesh(ob):
    me, mw = ob.data, ob.matrix_world
    co = [0.0] * (len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    verts = [mw @ Vector(co[k:k + 3]) for k in range(0, len(co), 3)]
    return verts, [tuple(p.vertices) for p in me.polygons]


def connectivity_check(reg):
    """Every element must touch its network parent (AABB gap <= 2 mm) and every
    chain must end at an air handling unit."""
    by_id = {m["id"]: (ob, m) for ob, m in reg.objects}
    box = {m["id"]: world_aabb(ob) for ob, m in reg.objects}
    gaps, orphans, roots = [], [], set()
    for ob, m in reg.objects:
        if m["class"] == "Support":
            continue
        if m["parent"] is None:
            if m["type"] != "Air Handling Unit":
                orphans.append(m["id"])
            continue
        g = aabb_gap(box[m["id"]], box[m["parent"]])
        if g > 0.002:
            gaps.append((m["id"], m["parent"], round(g, 4)))
        k, guard = m["id"], 0
        while by_id[k][1]["parent"] is not None and guard < 10000:
            k, guard = by_id[k][1]["parent"], guard + 1
        if by_id[k][1]["type"] != "Air Handling Unit":
            orphans.append(m["id"])
        else:
            roots.add(k)
    n = sum(1 for _, m in reg.objects if m["class"] != "Support")
    return {"elements_checked": n, "gaps_over_2mm": gaps, "not_traced_to_ahu": orphans,
            "root_units": sorted(roots)}


def stage1_solids():
    out = []
    for ob in bpy.data.collections[STAGE1_ROOT].all_objects:
        if ob.type != "MESH" or ob.display_type in {"WIRE", "BOUNDS"}:   # hidden views still count
            continue
        if len(ob.data.polygons) == 0:
            continue
        verts, polys = world_mesh(ob)
        out.append((ob, world_aabb(ob), BVHTree.FromPolygons(verts, polys)))
    return out


class GridHash:
    def __init__(self, cell=4.0):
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


def clash_detection(reg):
    """Preliminary geometric clash detection.
    A) HVAC elements (supports excluded) vs Stage-1 solids: HARD = surfaces
       intersect or element enclosed; SOFT = vertex-to-surface clearance below
       SOFT_CLEARANCE.  B) Supply vs return ductwork: HARD.  C) Hangers/brackets
       vs ductwork of the same level and wing: HARD."""
    t0 = time.time()
    s1 = stage1_solids()
    gh = GridHash()
    for idx, (_, bb, _) in enumerate(s1):
        gh.insert(idx, bb)
    hv, sup = [], []
    for ob, m in reg.objects:
        verts, polys = world_mesh(ob)
        rec = (ob, m, world_aabb(ob), BVHTree.FromPolygons(verts, polys), verts, polys)
        (sup if m["class"] == "Support" else hv).append(rec)
    clashes, pairs_tested = [], 0

    def centre(verts, polys, pairs, side):
        pts = [sum((verts[v] for v in polys[p[side]]), Vector()) / len(polys[p[side]]) for p in pairs[:12]]
        return sum(pts, Vector()) / len(pts)

    for ob, m, bb, bvh, verts, polys in hv:                                    # A
        for idx in gh.query(bb):
            s_ob, s_bb, s_bvh = s1[idx]
            if not aabb_hit(bb, s_bb, SOFT_CLEARANCE):
                continue
            pairs_tested += 1
            hit = bvh.overlap(s_bvh)
            kind, loc, dist = None, None, 0.0
            if hit:
                kind, loc = "HARD", centre(verts, polys, hit, 0)
            elif all(s_bb[k] <= bb[k] and bb[k + 3] <= s_bb[k + 3] for k in range(3)):
                near = s_bvh.find_nearest(verts[0])
                if near[0] is not None and (verts[0] - near[0]).dot(near[1]) < 0:
                    kind, loc = "HARD (enclosed)", (Vector(bb[:3]) + Vector(bb[3:])) / 2
            if kind is None:
                dmin, vmin = SOFT_CLEARANCE, None
                for v in verts:
                    if s_bb[0] - dmin <= v.x <= s_bb[3] + dmin and s_bb[1] - dmin <= v.y <= s_bb[4] + dmin \
                            and s_bb[2] - dmin <= v.z <= s_bb[5] + dmin:
                        r = s_bvh.find_nearest(v, dmin)
                        if r[0] is not None and r[3] < dmin:
                            dmin, vmin = r[3], v
                if vmin is not None:
                    kind, loc, dist = "SOFT", vmin, dmin
            if kind:
                clashes.append({"kind": kind, "hvac_id": m["id"], "hvac_type": m["type"], "hvac_object": ob.name,
                                "other": s_ob.name, "other_category": s_ob.get("BIM_Category", ""),
                                "level": m["level"], "location": [round(c, 3) for c in loc],
                                "clearance_m": round(dist, 4)})
    hgh = GridHash(3.0)
    for k, rec in enumerate(hv):
        hgh.insert(k, rec[2])
    for a, (ob, m, bb, bvh, verts, polys) in enumerate(hv):                  # B
        if m["system"] != "Supply Air" or m["class"] == "Mechanical Equipment":
            continue
        for b in hgh.query(bb):
            ob2, m2, bb2, bvh2, _, _ = hv[b]
            if m2["system"] != "Return Air" or not aabb_hit(bb, bb2):
                continue
            pairs_tested += 1
            hit = bvh.overlap(bvh2)
            if hit:
                clashes.append({"kind": "HARD (SA/RA)", "hvac_id": m["id"], "hvac_type": m["type"],
                                "hvac_object": ob.name, "other": ob2.name, "other_category": m2["type"],
                                "level": m["level"], "location": [round(c, 3) for c in centre(verts, polys, hit, 0)],
                                "clearance_m": 0.0})
    for sob, sm, sbb, sbvh, sverts, spolys in sup:                            # C
        for b in hgh.query(sbb):
            ob2, m2, bb2, bvh2, _, _ = hv[b]
            if m2["class"] == "Mechanical Equipment" or not aabb_hit(sbb, bb2):
                continue
            if sm["wing"] != "WE" and (m2["wing"] != sm["wing"] or m2["level"] != sm["level"]):
                continue
            pairs_tested += 1
            hit = sbvh.overlap(bvh2)
            if hit:
                clashes.append({"kind": "HARD (support)", "hvac_id": m2["id"], "hvac_type": m2["type"],
                                "hvac_object": ob2.name, "other": sob.name, "other_category": "Support",
                                "level": m2["level"], "location": [round(c, 3) for c in centre(sverts, spolys, hit, 0)],
                                "clearance_m": 0.0})
    return {"clashes": clashes, "stage1_solids": len(s1), "hvac_elements": len(hv),
            "support_objects": len(sup), "pairs_tested": pairs_tested, "seconds": round(time.time() - t0, 2)}


def clash_markers(reg, result):
    for k, c in enumerate(result["clashes"], 1):
        acc = Acc()
        x, y, z = c["location"]
        r = 0.18
        acc.loft([[Vector((x - r, y, z)), Vector((x, y - r, z)), Vector((x + r, y, z)), Vector((x, y + r, z))],
                  [Vector((x - r * 0.01, y, z + r)), Vector((x, y - r * 0.01, z + r)),
                   Vector((x + r * 0.01, y, z + r)), Vector((x, y + r * 0.01, z + r))]])
        acc.loft([[Vector((x - r * 0.01, y, z - r)), Vector((x, y - r * 0.01, z - r)),
                   Vector((x + r * 0.01, y, z - r)), Vector((x, y + r * 0.01, z - r))],
                  [Vector((x - r, y, z)), Vector((x, y - r, z)), Vector((x + r, y, z)), Vector((x, y + r, z))]])
        ob = make_obj(f"CLASH_{k:04d}_{c['kind'].split()[0]}", acc, [reg.M["CLASH"]], reg.C["CLASH"])
        for key in ("kind", "hvac_id", "other", "level"):
            ob["CLASH_" + key] = c[key]


def clash_report_text(result):
    cl = result["clashes"]
    cnt = defaultdict(int)
    for c in cl:
        cnt[c["kind"]] += 1
    L = ["HORIZON BUSINESS CENTER - STAGE 2 HVAC - PRELIMINARY CLASH REPORT",
         "=" * 72,
         "Tests  A: HVAC elements vs Stage-1 solids (hard = surfaces intersect or element enclosed;",
         f"          soft = vertex-to-surface clearance < {SOFT_CLEARANCE * 1000:.0f} mm)",
         "        B: supply air vs return air ductwork (hard)",
         "        C: hangers / brackets vs ductwork of the same level and wing (hard)",
         "Not tested: hangers vs Stage 1 (rods are fixed to the slab and beam soffits by design).",
         f"Stage-1 solids: {result['stage1_solids']}   HVAC elements: {result['hvac_elements']}   "
         f"support objects: {result['support_objects']}",
         f"Candidate pairs tested (after AABB/grid filtering): {result['pairs_tested']}   "
         f"time: {result['seconds']} s",
         "-" * 72,
         f"TOTAL CLASHES: {len(cl)}" + ("" if not cl else "   (" + ", ".join(f"{k}: {v}" for k, v in sorted(cnt.items())) + ")"),
         "-" * 72]
    for k, c in enumerate(cl, 1):
        L.append(f"{k:04d}  {c['kind']:<16} {c['level']:<8} {c['hvac_id']:<18} {c['hvac_type']:<28} x "
                 f"{c['other']}  [{c['other_category']}]  @ {c['location']}"
                 + (f"  clearance {c['clearance_m'] * 1000:.1f} mm" if c["kind"] == "SOFT" else ""))
    if not cl:
        L.append("No hard or soft clashes found.")
    return "\n".join(L) + "\n"


def integrity_check(before, after):
    changed = [n for n in before if n in after and before[n] != after[n]]
    missing = [n for n in before if n not in after]
    added = [n for n in after if n not in before]
    return {"stage1_objects_before": len(before), "stage1_objects_after": len(after),
            "modified": changed, "missing": missing, "added_to_stage1": added,
            "intact": not (changed or missing or added)}


# =============================================================================
# 10. QUANTITIES, ELEMENT METADATA (animated CAD drawings), DESIGN CHECKS
# =============================================================================
CAD_LAYER = {"DUCT_RECT": "DUCT", "DUCT_ROUND": "DUCT", "ELBOW": "DUCT", "REDUCER": "DUCT", "TEE": "DUCT",
             "CROSS": "DUCT", "RISER_TEE": "DUCT", "END_CAP": "DUCT", "DAMPER_VCD": "DAMP",
             "DAMPER_FIRE": "DAMP", "ATTENUATOR": "ACCS", "VAV": "EQPM", "AHU": "EQPM",
             "AT_SUPPLY": "CDFF", "AT_RETURN": "CDFF", "SUPPORT": "HNGR"}


def cad_layer(m):
    tail = CAD_LAYER.get(m["plan_symbol"], "MISC")
    if tail in ("DUCT", "DAMP", "ACCS"):
        sysc = {"Supply Air": "SUPP", "Return Air": "RETN"}.get(m["system"], "MISC")
        return f"M-HVAC-{sysc}" + ("" if tail == "DUCT" else f"-{tail}")
    return f"M-HVAC-{tail}"


def velocity_limit(m):
    if "RISER" in m["network"]:
        return v_max(0, riser=True)
    return v_max(m["flow_ls"] / 1000.0)


def compute_quantities(reg, site, F, RL, conn):
    els = [m for _, m in reg.objects]
    r3 = lambda v: round(v, 3)
    lengths = defaultdict(float)
    by_size = defaultdict(float)
    by_level = defaultdict(float)
    fitting_len = defaultdict(float)
    area = defaultdict(float)
    counts = defaultdict(int)
    by_level_counts = defaultdict(lambda: defaultdict(int))
    checks = []
    for m in els:
        counts[f"{m['class']} | {m['type']}"] += 1
        by_level_counts[m["level"]][m["type"]] += 1
        sysn = m["system"]
        if m["class"] == "Duct":
            shape = "Rectangular" if m["plan_symbol"] == "DUCT_RECT" else "Round"
            where = "Riser" if "RISER" in m["network"] else ("Roof" if m["level"] == "RF" and "ROOF" in m["network"]
                                                            else "Floor")
            lengths[f"{sysn} | {shape} | {where}"] += m["length_m"]
            by_size[f"{sysn} | {m['size']}"] += m["length_m"]
            by_level[f"{m['level']} | {sysn}"] += m["length_m"]
        elif m["class"] in ("Duct Fitting", "Duct Accessory") and m["length_m"] > 0:
            fitting_len[f"{sysn} | {m['type']}"] += m["length_m"]
        if m["sheet_area_m2"]:
            area[sysn] += m["sheet_area_m2"]
        if m.get("velocity_ms") is not None and m["flow_ls"] > 0:
            lim = velocity_limit(m)
            if m["velocity_ms"] > lim + 0.05:
                checks.append({"id": m["id"], "type": m["type"], "network": m["network"], "size": m["size"],
                               "flow_ls": m["flow_ls"], "velocity_ms": m["velocity_ms"], "limit_ms": lim})
    duct_total = defaultdict(float)
    for k, v in lengths.items():
        duct_total[k.split(" | ")[0]] += v
    fit_total = defaultdict(float)
    for k, v in fitting_len.items():
        fit_total[k.split(" | ")[0]] += v
    n = len(site.occ)
    zones = defaultdict(int)
    for l in F["lanes"]:
        for t in l["zones"]:
            zones[t] += 1
    hangers = sum(v for k, v in reg.support_counts.items() if "_SUP_" in k)
    Q = {
        "project": site.D.get("project", "HORIZON BUSINESS CENTER"), "stage": 2, "units": "m, m2, L/s, m/s",
        "basis": {"supply_rate_perimeter_ls_m2": RATE_PERIM, "supply_rate_interior_ls_m2": RATE_INT,
                  "return_fraction": RA_FRACTION, "velocity_limits_ms": {"main >=1.5 m3/s": 10.0,
                  "main >=0.5 m3/s": 8.0, "other": 6.0, "risers": 9.0},
                  "horizontal_duct_depth_m": MAIN_H, "flange_joint_spacing_m": JOINT_RECT,
                  "hanger_spacing_m": HANGER_SPACING},
        "airflow": {
            "per_floor_per_wing_supply_ls": round(F["floor"] * 1000, 1),
            "per_floor_per_wing_return_ls": round(F["return"] * 1000, 1),
            "supply_mains_ls": {k: round(F[k] * 1000, 1) for k in ("WSM-S", "WSM-N", "ESM-S", "ESM-N")},
            "link_lobby_diffusers_ls_each": round(F["q_lobby_each"] * 1000, 1),
            "return_per_wing_tip_per_floor_ls": {t: round(o["q"] * 1000, 1) for t, o in RL.items()},
            "return_grilles_per_floor_per_wing": sum(len(o["grilles"]) for o in RL.values()),
            "vav_zones_per_floor_per_wing": dict(zones),
            "ahu_supply_ls": {f"AHU-{w}": round(n * F["floor"] * 1000, 1) for w in ("W", "E")},
            "ahu_return_ls": {f"AHU-{w}": round(n * F["return"] * 1000, 1) for w in ("W", "E")},
            "building_supply_m3h": round(2 * n * F["floor"] * 3600),
        },
        "duct_length_m": {
            "total_straight_duct": r3(sum(duct_total.values())),
            "by_system": {k: r3(v) for k, v in sorted(duct_total.items())},
            "by_system_shape_location": {k: r3(v) for k, v in sorted(lengths.items())},
            "fittings_and_accessories_centreline": {k: r3(v) for k, v in sorted(fitting_len.items())},
            "network_centreline_total_by_system": {k: r3(duct_total[k] + fit_total[k]) for k in sorted(duct_total)},
            "by_size": {k: r3(v) for k, v in sorted(by_size.items())},
            "by_level": {k: r3(v) for k, v in sorted(by_level.items())},
        },
        "sheet_metal_area_m2": {k: round(v, 1) for k, v in sorted(area.items())},
        "sheet_metal_area_note": "straight ducts + elbows + reducers (developed surface, no seams/waste)",
        "element_counts": dict(sorted(counts.items())),
        "element_counts_by_level": {k: dict(sorted(v.items())) for k, v in sorted(by_level_counts.items())},
        "supports": {"trapeze_hangers": hangers, "roof_supports": reg.support_counts.get("ROOF_SUP", 0),
                     "riser_floor_brackets": reg.support_counts.get("RISER", 0),
                     "threaded_rod_total_m": round(reg.rod_length, 1)},
        "objects": {"hvac_elements": len(els), "registered_supports_objects":
                    sum(1 for m in els if m["class"] == "Support")},
        "design_checks": {"velocity_exceedances": checks, "coordination_notes": reg.notes,
                          "connectivity": {"elements_checked": conn["elements_checked"],
                                           "gaps_over_2mm": len(conn["gaps_over_2mm"]),
                                           "not_traced_to_ahu": len(conn["not_traced_to_ahu"]),
                                           "networks_root_units": conn["root_units"]}},
    }
    return Q


def element_metadata(reg, site):
    total = len(reg.elements)
    nets = defaultdict(list)
    out = []
    for ob, m in reg.objects:
        bb = world_aabb(ob)
        rec = dict(m)
        rec["object"] = ob.name
        rec["cad_layer"] = cad_layer(m)
        rec["bbox"] = [round(c, 3) for c in bb]
        rec["draw_t"] = round(m["draw_order"] / total, 5)
        ob["HVAC_cad_layer"] = rec["cad_layer"]
        ob["HVAC_draw_t"] = rec["draw_t"]
        nets[m["network"]].append(m["id"])
        out.append(rec)
    return {"project": site.D.get("project", "HORIZON BUSINESS CENTER"), "stage": 2, "units": "metres",
            "coordinates": "Blender world = project coordinates (grid 1/A at origin)",
            "draw_order_note": "draw_order follows the air path from each AHU outward (AHU, roof duct, "
                               "riser, floor mains, branches, terminals); draw_t = draw_order / total "
                               "for timeline mapping; parent = network element towards the AHU; "
                               "path = centreline polyline (or insertion point) for 2D drafting",
            "plan_symbols": sorted({m["plan_symbol"] for m in reg.elements}),
            "cad_layers": sorted({r["cad_layer"] for r in out}),
            "networks": {k: v for k, v in sorted(nets.items())},
            "elements": out}


def write_text(name, body):
    t = bpy.data.texts.get(name) or bpy.data.texts.new(name)
    t.from_string(body)


def elements_json(meta):
    """Readable JSON: header keys indented, one element per line."""
    head = {k: v for k, v in meta.items() if k != "elements"}
    txt = json.dumps(head, indent=1)[:-2]
    rows = ",\n  ".join(json.dumps(e, separators=(",", ":")) for e in meta["elements"])
    return txt + ',\n "elements": [\n  ' + rows + "\n ]\n}\n"


# =============================================================================
# 11. VIEWS (exposed engineering view, interior camera) AND MAIN
# =============================================================================
def find_layer_collection(lc, name):
    if lc.collection.name == name:
        return lc
    for ch in lc.children:
        r = find_layer_collection(ch, name)
        if r:
            return r
    return None


def setup_views(site, C):
    exposed = VIEW_MODE == "EXPOSED"
    vl = bpy.context.view_layer
    for coll in bpy.data.collections[STAGE1_ROOT].children_recursive:
        if coll.name.endswith("_ENVELOPE"):
            lc = find_layer_collection(vl.layer_collection, coll.name)
            if lc:
                lc.exclude = exposed
    for name in ("RF_SLAB", "RF_PARAPET"):
        ob = bpy.data.objects.get(name)
        if ob:
            ob.hide_render = exposed
            try:
                ob.hide_set(exposed)
            except RuntimeError:
                pass
    # static interior camera (no animation) - level 03, west wing, looking north-west
    L = site.lv(2)
    cam = bpy.data.cameras.new("CAM_HVAC_Interior_L03")
    cam.lens, cam.sensor_width, cam.clip_start, cam.clip_end = 18.0, 36.0, 0.05, 300.0
    ob = bpy.data.objects.new("CAM_HVAC_Interior_L03", cam)
    ob.location = Vector((site.gx[2] - 0.9, site.gy[1] + 6.2, L["z"] + 1.75))
    target = Vector((site.gx[0] + 4.0, site.gy[4] + 2.0, L["ceil"] + 0.10))
    ob.rotation_euler = (target - ob.location).to_track_quat("-Z", "Y").to_euler()
    ob["HBC_Stage"] = 2
    C["VIEW"].objects.link(ob)
    # static full-building perspective from the courtyard (all six floors visible)
    cam = bpy.data.cameras.new("CAM_HVAC_Building_Perspective")
    cam.lens, cam.sensor_width, cam.clip_start, cam.clip_end = 30.0, 36.0, 0.5, 600.0
    ob2 = bpy.data.objects.new("CAM_HVAC_Building_Perspective", cam)
    ob2.location = Vector((-site.bx * 0.51, -site.by * 0.54, 4.0))      # low south-west view
    target = Vector((site.bx * 0.41, site.by * 0.45, 12.0))
    ob2.rotation_euler = (target - ob2.location).to_track_quat("-Z", "Y").to_euler()
    ob2["HBC_Stage"] = 2
    C["VIEW"].objects.link(ob2)
    return ob


def setup_backdrop():
    """Light-grey backdrop for camera rays only (Light Path 'Is Camera Ray');
    the Stage-1 world lighting itself is left unchanged."""
    w = bpy.context.scene.world
    if w is None or w.node_tree is None:
        return
    nt = w.node_tree
    bg2 = nt.nodes.get("HBC_CameraBackdrop")
    if bg2 is None:
        out = next((n for n in nt.nodes if n.type == "OUTPUT_WORLD"), None)
        if out is None or not out.inputs["Surface"].links:
            return
        src = out.inputs["Surface"].links[0].from_socket
        lp = nt.nodes.new("ShaderNodeLightPath")
        bg2 = nt.nodes.new("ShaderNodeBackground")
        bg2.name = "HBC_CameraBackdrop"
        mix = nt.nodes.new("ShaderNodeMixShader")
        mix.name = "HBC_CameraBackdropMix"
        nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs[0])
        nt.links.new(src, mix.inputs[1])
        nt.links.new(bg2.outputs["Background"], mix.inputs[2])
        nt.links.new(mix.outputs[0], out.inputs["Surface"])
    bg2.inputs["Color"].default_value = (*BACKDROP, 1.0)
    bg2.inputs["Strength"].default_value = 1.0


def main():
    t0 = time.time()
    D = load_design()
    site = Site(D)
    before = stage1_snapshot()
    remove_stage2()
    M = build_materials()
    C = build_collections(site)
    reg = Registry(M, C)
    F = floor_flows(site)
    RL = return_layout(site, F)
    for wing in ("W", "E"):
        build_plant_and_risers(reg, site, F, RL, wing, f"AHU-{wing}")
        for i in site.occ:
            build_floor_supply(reg, site, F, i, wing)
            build_floor_return(reg, site, F, RL, i, wing)
    build_supports(reg)
    bpy.context.view_layer.update()                     # refresh matrix_world of the new objects
    t_build = time.time() - t0
    print(f"[HVAC] {len(reg.elements)} elements built in {t_build:.1f} s - verifying ...")
    conn = connectivity_check(reg)
    clash = clash_detection(reg)
    clash_markers(reg, clash)
    Q = compute_quantities(reg, site, F, RL, conn)
    Q["clash_summary"] = {"total": len(clash["clashes"]),
                          "by_kind": {k: sum(1 for c in clash["clashes"] if c["kind"] == k)
                                      for k in sorted({c["kind"] for c in clash["clashes"]})}}
    meta = element_metadata(reg, site)
    setup_views(site, C)
    setup_backdrop()
    integ = integrity_check(before, stage1_snapshot())
    Q["stage1_integrity"] = {k: (len(v) if isinstance(v, list) else v) for k, v in integ.items()}
    write_text(OUT_TEXTS[0], elements_json(meta))
    write_text(OUT_TEXTS[1], json.dumps(Q, indent=2))
    write_text(OUT_TEXTS[2], clash_report_text(clash))
    sc = bpy.context.scene
    sc["HBC_Stage"] = 2
    sc["HBC_HVAC_Elements"] = len(reg.elements)
    dl = Q["duct_length_m"]
    print("=" * 72)
    print(" HORIZON BUSINESS CENTER - STAGE 2 HVAC MODEL")
    print("=" * 72)
    print(f" Build {t_build:.1f} s | total {time.time() - t0:.1f} s | elements {len(reg.elements)}")
    print(f" Supply per floor/wing {Q['airflow']['per_floor_per_wing_supply_ls']} L/s | "
          f"AHU-W/E {Q['airflow']['ahu_supply_ls']['AHU-W']} L/s each")
    print(f" Straight duct: {dl['by_system']} m | network centreline {dl['network_centreline_total_by_system']}")
    print(f" Connectivity: {conn['elements_checked']} checked, gaps {len(conn['gaps_over_2mm'])}, "
          f"untraced {len(conn['not_traced_to_ahu'])}, roots {conn['root_units']}")
    print(f" Clashes: {Q['clash_summary']} | pairs tested {clash['pairs_tested']} in {clash['seconds']} s")
    print(f" Velocity exceedances: {len(Q['design_checks']['velocity_exceedances'])}")
    print(f" Stage 1 intact: {integ['intact']} ({integ['stage1_objects_after']} objects, "
          f"{len(integ['modified'])} modified, {len(integ['missing'])} missing)")
    print(f" Reports: {', '.join(OUT_TEXTS)} (Text Editor)")
    print("=" * 72)
    return reg, Q, clash, conn, integ


if __name__ == "__main__":
    main()
