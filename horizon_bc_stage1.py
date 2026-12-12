"""
===============================================================================
 HORIZON BUSINESS CENTER  -  BIM MEP ENGINEERING PRESENTATION
 STAGE 1 : ARCHITECTURAL + STRUCTURAL MODEL
-------------------------------------------------------------------------------
 Target   : Blender 5.3.1  (bpy + Python standard library only)
 Usage    : Scripting workspace -> New -> paste -> Run Script (Alt+P)
 Re-run   : safe; the scene is wiped and rebuilt every time.

 BUILDING SUMMARY
   - Six occupied storeys (L01-L06) + roof (RF). H-shaped plan.
   - Regular 8.4 x 8.4 m RC frame; grids 1-8 (X) and A-J (Y; I and O skipped), 58.8 x 67.2 m.
   - Two 16.8 m deep office wings linked by a 3-bay bridge that houses
     the central circulation core (2 stairs, 6 lifts, lift lobby,
     6 perimeter MEP risers).
   - Four escape-stair cores with MEP risers at the tips of the H.
   - Pad footings + pedestals + tie beams; RC rafts under all cores.
   - Unitised curtain wall with 1.4 m mullion module and spandrels.

 STAGE-2 HOOKS
   - Every element carries BIM_* custom properties (category, level, mark).
   - Shafts and lifts have wire-box reference empties (not rendered).
   - Text block "HBC_DesignData.json" stores grids, levels, core layout,
     shaft coordinates and wall openings for the MEP scripts.
===============================================================================
"""

import bpy
import bmesh
import json
import math
from mathutils import Vector, Euler

# =============================================================================
# 1. PROJECT PARAMETERS (metres)
# =============================================================================
PROJECT_NAME = "HORIZON BUSINESS CENTER"
PROJECT_CODE = "HBC"
RENDER_ENGINE = "EEVEE"       # "EEVEE" (presentation) | "WORKBENCH" (Navisworks look) | "CYCLES"
ADD_SIGNAGE = True
FPS, DURATION_S = 30, 40      # 40-second presentation timeline (no animation yet)

# --- Structural grid ---------------------------------------------------------
BAY = 8.4
GRID_X_NAMES = [str(i + 1) for i in range(8)]          # 1..8 -> lines of constant X
GRID_Y_NAMES = list("ABCDEFGHJ")                        # A..J (I, O skipped per drafting practice)
GRID_X = [round(i * BAY, 3) for i in range(len(GRID_X_NAMES))]   # 0.0 .. 58.8
GRID_Y = [round(j * BAY, 3) for j in range(len(GRID_Y_NAMES))]   # 0.0 .. 67.2
BLD_X, BLD_Y = GRID_X[-1], GRID_Y[-1]

# --- Levels: code, name, top-of-slab elevation, occupied ---------------------
LEVELS = [
    ("L01", "Level 01 - Ground Floor", 0.0, True),
    ("L02", "Level 02", 4.5, True),
    ("L03", "Level 03", 8.4, True),
    ("L04", "Level 04", 12.3, True),
    ("L05", "Level 05", 16.2, True),
    ("L06", "Level 06", 20.1, True),
    ("RF", "Roof", 24.0, False),
]
Z = [lv[2] for lv in LEVELS]
N_OCC = sum(1 for lv in LEVELS if lv[3])                # must be 6
ROOF_Z = Z[-1]

# --- H-shaped footprint on grid lines (x0, x1, y0, y1) -----------------------
WING_W = (GRID_X[0], GRID_X[2], GRID_Y[0], GRID_Y[8])   # grids 1-3 / A-J
WING_E = (GRID_X[5], GRID_X[7], GRID_Y[0], GRID_Y[8])   # grids 6-8 / A-J
LINK = (GRID_X[2], GRID_X[5], GRID_Y[3], GRID_Y[5])     # grids 3-6 / D-F
FOOTPRINT = [WING_W, WING_E, LINK]
EDGE = 0.40                                             # slab edge beyond perimeter grid

# --- Structure ---------------------------------------------------------------
SLAB_T = 0.25
GROUND_SLAB_T = 0.20
BEAM_W, BEAM_D = 0.40, 0.70                              # overall depth incl. slab
COL_SIZE = [0.70, 0.70, 0.60, 0.60, 0.60, 0.60]          # L01..L06 square RC columns
CORE_T = 0.30                                           # RC core walls
STAIR_WALL_T = 0.25                                     # RC stair enclosures (wings)
SHAFT_T = 0.20                                          # shaft / lift partition walls
PARAPET_H, PARAPET_T = 1.10, 0.20
CORE_TOP = 28.0                                         # lift overrun / stair penthouse
PENTHOUSE_TOP = 27.3                                    # wing stair penthouses
RISER_TOP = 25.5                                        # wing riser upstands
ROOF_CAP_T = 0.30

# --- Foundations -------------------------------------------------------------
FOUND_BOT = -2.00
FOOTING_SIZE, FOOTING_T = 2.80, 0.80                    # pad footing 2.8 x 2.8 x 0.8
PEDESTAL = 0.90
RAFT_TOP = FOUND_BOT + FOOTING_T                        # -1.20 (also lift-pit floor)
TIE_W, TIE_TOP, TIE_BOT = 0.40, -GROUND_SLAB_T, -0.80

# --- Central core: outer box centred on the link, inner layout in (u, v) -----
CORE_IN_W, CORE_IN_L = 8.10, 17.80
_cy = 0.5 * (LINK[2] + LINK[3])
CORE_OUT = (GRID_X[3] - CORE_T / 2, GRID_X[4] + CORE_T / 2,
            _cy - CORE_IN_L / 2 - CORE_T, _cy + CORE_IN_L / 2 + CORE_T)
CX0, CY0 = CORE_OUT[0] + CORE_T, CORE_OUT[2] + CORE_T   # inner origin (u = v = 0)

# Core zones in local (u0, u1, v0, v1); u -> +X, v -> +Y
CORE_ZONES = {
    "S1":     (0.00, 6.40, 0.00, 3.10),    # stair 1 (landing west)
    "ELEC":   (6.60, 8.10, 0.00, 3.10),    # electrical riser
    "HVAC-W": (0.00, 3.95, 3.30, 4.70),    # supply/return air riser -> west wing
    "HVAC-E": (4.15, 8.10, 3.30, 4.70),    # supply/return air riser -> east wing
    "P1":     (0.00, 2.50, 4.90, 7.30),    # passenger lifts (open north)
    "P2":     (2.70, 5.40, 4.90, 7.30),
    "P3":     (5.60, 8.10, 4.90, 7.30),
    "LOBBY":  (0.00, 8.10, 7.50, 10.30),   # through lift lobby (open W + E)
    "P4":     (0.00, 2.50, 10.50, 12.90),  # passenger lifts (open south)
    "P5":     (2.70, 5.40, 10.50, 12.90),
    "FF6":    (5.60, 8.10, 10.50, 12.90),  # fire-fighting / goods lift
    "PLB-W":  (0.00, 3.95, 13.10, 14.50),  # plumbing + fire protection -> west
    "PLB-E":  (4.15, 8.10, 13.10, 14.50),  # plumbing + fire protection -> east
    "ICT":    (0.00, 1.50, 14.70, 17.80),  # ICT / low-voltage riser
    "S2":     (1.70, 8.10, 14.70, 17.80),  # stair 2 (landing east)
}
CORE_PARTITIONS = [  # 200 mm walls between zones (u0, u1, v0, v1)
    (6.40, 6.60, 0.00, 3.10), (0.00, 8.10, 3.10, 3.30), (3.95, 4.15, 3.30, 4.70),
    (0.00, 8.10, 4.70, 4.90), (2.50, 2.70, 4.90, 7.30), (5.40, 5.60, 4.90, 7.30),
    (2.50, 2.70, 10.50, 12.90), (5.40, 5.60, 10.50, 12.90), (0.00, 8.10, 12.90, 13.10),
    (3.95, 4.15, 13.10, 14.50), (0.00, 8.10, 14.50, 14.70), (1.50, 1.70, 14.70, 17.80),
]
LIFT_FRONTS = [(7.30, 7.50), (10.30, 10.50)]            # v-ranges of lift door walls
LIFT_DOOR_U = [1.25, 4.05, 6.85]                         # lift door centres (u)
LIFT_DOOR_W, LIFT_DOOR_H = 1.10, 2.30

# --- Wing-tip service cores (defined for the SW tip, mirrored to the others) -
WT_STAIR = (9.00, 12.60, 0.60, 7.50)        # outer box of stair enclosure
WT_RISER = (12.60, 14.60, 0.60, 3.00)       # outer box of MEP riser
WT_RAFT = (8.80, 14.80, 0.40, 7.70)
WING_TIPS = [  # tag, mirror_x, mirror_y, stair id, riser id
    ("SW", False, False, "S3", "MS-SW"),
    ("NW", False, True, "S4", "MS-NW"),
    ("SE", True, False, "S5", "MS-SE"),
    ("NE", True, True, "S6", "MS-NE"),
]

# --- Stairs ------------------------------------------------------------------
MAX_RISER, MAX_GOING = 0.175, 0.28
FLIGHT_GAP, LANDING_D, LANDING_T, WAIST = 0.30, 1.50, 0.20, 0.25

# --- Curtain wall (offsets measured outward from slab edge) ------------------
CW_MODULE = 1.40
CW_SPANDREL_H = 0.85      # below each slab (covers beam + ceiling void)
CW_UPSTAND = 0.15         # above each slab
OFF_MULLION = (0.02, 0.22)
OFF_TRANSOM = (0.02, 0.20)
OFF_GLASS = (0.105, 0.125)
OFF_SPANDREL = (0.13, 0.17)
MULLION_W, TRANSOM_H = 0.06, 0.08

# --- Site / annotation -------------------------------------------------------
GROUND_Z = FOUND_BOT - 0.02
BUBBLE_R, BUBBLE_GAP = 1.20, 6.0

EPS = 1e-4
BOX_FACES = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))


# =============================================================================
# 2. GENERIC HELPERS
# =============================================================================
def safe_set(target, attr, value):
    """Set an RNA property if it exists in this Blender build."""
    try:
        if hasattr(target, attr):
            setattr(target, attr, value)
            return True
    except Exception:
        pass
    return False


def top_of(i):
    """Top elevation of the storey that starts at LEVELS[i]."""
    return Z[i + 1] if i + 1 < len(Z) else CORE_TOP


def slab_t(i):
    return GROUND_SLAB_T if i == 0 else SLAB_T


def in_rect(x, y, r, tol=1e-6):
    return r[0] - tol <= x <= r[1] + tol and r[2] - tol <= y <= r[3] + tol


def in_footprint(x, y):
    return any(in_rect(x, y, r) for r in FOOTPRINT)


def in_core(x, y):
    return in_rect(x, y, CORE_OUT)


def core_rect(u0, u1, v0, v1):
    return (CX0 + u0, CX0 + u1, CY0 + v0, CY0 + v1)


def mirror_fn(mx, my):
    return lambda x, y: ((BLD_X - x) if mx else x, (BLD_Y - y) if my else y)


def map_box(b, xf):
    (x0, y0), (x1, y1) = xf(b[0], b[2]), xf(b[1], b[3])
    return (min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)) + tuple(b[4:])


class MeshBuilder:
    """Accumulates boxes / polyhedra and emits one clean mesh object."""

    def __init__(self):
        self.verts, self.faces = [], []

    def box(self, x0, x1, y0, y1, z0, z1):
        x0, x1 = sorted((x0, x1))
        y0, y1 = sorted((y0, y1))
        z0, z1 = sorted((z0, z1))
        if x1 - x0 < EPS or y1 - y0 < EPS or z1 - z0 < EPS:
            return
        b = len(self.verts)
        self.verts += [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                       (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
        self.faces += [tuple(b + k for k in f) for f in BOX_FACES]

    def boxes(self, items, xf=None):
        for b in items:
            self.box(*(map_box(b, xf) if xf else b))

    def add(self, verts, faces):
        b = len(self.verts)
        self.verts += list(verts)
        self.faces += [tuple(b + k for k in f) for f in faces]

    def build(self, name, mat, coll, props=None, recalc_normals=False):
        if not self.faces:
            return None
        return create_mesh_object(name, self.verts, self.faces, mat, coll, props, recalc_normals)


def create_mesh_object(name, verts, faces, mat, coll, props=None, recalc_normals=False):
    """Mesh object with its origin at the bottom-centre of its bounding box."""
    xs, ys, zs = zip(*verts)
    org = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, min(zs))
    local = [(v[0] - org[0], v[1] - org[1], v[2] - org[2]) for v in verts]
    me = bpy.data.meshes.new(name)
    me.from_pydata(local, [], faces)
    if recalc_normals:
        bm = bmesh.new()
        bm.from_mesh(me)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        bm.to_mesh(me)
        bm.free()
    me.validate(clean_customdata=False)
    me.update()
    if mat:
        me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    ob.location = org
    coll.objects.link(ob)
    for k, v in (props or {}).items():
        ob[k] = v
    return ob


def bim(category, level, mark="", **extra):
    d = {"BIM_Project": PROJECT_NAME, "BIM_Category": category, "BIM_Level": level, "BIM_Mark": mark}
    d.update({"BIM_" + k: v for k, v in extra.items()})
    return d


def rect_union_mesh(includes, excludes, z0, z1):
    """Watertight extrusion of a rectilinear region (union of includes minus
    excludes). Used for floor slabs with core/stair/shaft openings."""
    xs = sorted({round(v, 4) for r in includes + excludes for v in (r[0], r[1])})
    ys = sorted({round(v, 4) for r in includes + excludes for v in (r[2], r[3])})

    def strictly_in(px, py, r):
        return r[0] < px < r[1] and r[2] < py < r[3]

    filled = {}
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            cx, cy = (xs[i] + xs[i + 1]) / 2, (ys[j] + ys[j + 1]) / 2
            filled[(i, j)] = (any(strictly_in(cx, cy, r) for r in includes)
                              and not any(strictly_in(cx, cy, r) for r in excludes))
    verts, faces, vid = [], [], {}

    def V(i, j, k):
        key = (i, j, k)
        if key not in vid:
            vid[key] = len(verts)
            verts.append((xs[i], ys[j], z1 if k else z0))
        return vid[key]

    for (i, j), f in filled.items():
        if not f:
            continue
        faces.append((V(i, j, 1), V(i + 1, j, 1), V(i + 1, j + 1, 1), V(i, j + 1, 1)))
        faces.append((V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0)))
        if not filled.get((i, j - 1)):
            faces.append((V(i, j, 0), V(i + 1, j, 0), V(i + 1, j, 1), V(i, j, 1)))
        if not filled.get((i, j + 1)):
            faces.append((V(i + 1, j + 1, 0), V(i, j + 1, 0), V(i, j + 1, 1), V(i + 1, j + 1, 1)))
        if not filled.get((i - 1, j)):
            faces.append((V(i, j + 1, 0), V(i, j, 0), V(i, j, 1), V(i, j + 1, 1)))
        if not filled.get((i + 1, j)):
            faces.append((V(i + 1, j, 0), V(i + 1, j + 1, 0), V(i + 1, j + 1, 1), V(i + 1, j, 1)))
    return verts, faces


def wall_boxes(axis, a0, a1, b0, b1, z0, z1, openings=()):
    """Straight wall split around rectangular openings.
    axis 'X': wall runs along X (a = x, b = y); 'Y': runs along Y.
    openings: iterable of (s0, s1, oz0, oz1) in absolute coordinates."""
    cuts = {a0, a1}
    for s0, s1, _, _ in openings:
        cuts.add(min(max(s0, a0), a1))
        cuts.add(min(max(s1, a0), a1))
    cuts = sorted(cuts)
    out = []
    for c0, c1 in zip(cuts, cuts[1:]):
        if c1 - c0 < EPS:
            continue
        m = 0.5 * (c0 + c1)
        holes = sorted((max(o[2], z0), min(o[3], z1)) for o in openings
                       if o[0] < m < o[1] and o[3] > z0 and o[2] < z1)
        zc, spans = z0, []
        for h0, h1 in holes:
            if h0 > zc + EPS:
                spans.append((zc, h0))
            zc = max(zc, h1)
        if z1 > zc + EPS:
            spans.append((zc, z1))
        for za, zb in spans:
            out.append((c0, c1, b0, b1, za, zb) if axis == "X" else (b0, b1, c0, c1, za, zb))
    return out


def stair_geometry(mb, run_axis, a0, a1, b0, b1, landing_at_min, first_lane_min,
                   z0, h, prev_landing_s=None, xf=None, landing_only=False):
    """Two-flight (dog-leg) RC stair inside an enclosure.
    Run along run_axis between a0..a1, width b0..b1. Returns landing depth s_a."""
    run, width = a1 - a0, b1 - b0
    fw = (width - FLIGHT_GAP) / 2

    def to_xy(s, t):
        a = a0 + s if landing_at_min else a1 - s
        p = (a, b0 + t) if run_axis == "X" else (b0 + t, a)
        return xf(*p) if xf else p

    def add_box(s0, s1, t0, t1, za, zb):
        (x0, y0), (x1, y1) = to_xy(s0, t0), to_xy(s1, t1)
        mb.box(x0, x1, y0, y1, za, zb)

    if landing_only:                                 # top (roof) arrival landing
        land_s = prev_landing_s if prev_landing_s is not None else LANDING_D
        add_box(0, land_s, 0, width, z0 - LANDING_T, z0)
        return land_s

    n = 2 * math.ceil(h / (2 * MAX_RISER))           # even riser count, <= 175 mm
    r, nf = h / n, n // 2
    g = min(MAX_GOING, (run - 2 * LANDING_D) / (nf - 1))
    s_a = run - LANDING_D - (nf - 1) * g            # floor-landing depth for this storey
    land_s = s_a if prev_landing_s is None else min(s_a, prev_landing_s)
    add_box(0, land_s, 0, width, z0 - LANDING_T, z0)  # floor landing

    # Mid landing
    add_box(run - LANDING_D, run, 0, width, z0 + h / 2 - LANDING_T, z0 + h / 2)

    # Sawtooth flight profile (s, q): risers, treads, inclined waist soffit
    prof = [(0.0, 0.0)]
    for k in range(nf):
        prof.append((k * g, (k + 1) * r))
        if k < nf - 1:
            prof.append(((k + 1) * g, (k + 1) * r))
    wv = WAIST / math.cos(math.atan2(r, g))
    prof.append(((nf - 1) * g, nf * r - wv))
    prof.append((max((wv - r) * g / r, 0.0), 0.0))

    lane_a = (0.0, fw) if first_lane_min else (width - fw, width)
    lane_b = (width - fw, width) if first_lane_min else (0.0, fw)
    for (t0, t1), s_start, direction, zb in ((lane_a, s_a, 1, z0),
                                             (lane_b, run - LANDING_D, -1, z0 + h / 2)):
        verts = []
        for t in (t0, t1):
            for p, q in prof:
                x, y = to_xy(s_start + direction * p, t)
                verts.append((x, y, zb + q))
        m = len(prof)
        faces = [tuple(range(m)), tuple(range(2 * m - 1, m - 1, -1))]
        faces += [(k, (k + 1) % m, m + (k + 1) % m, m + k) for k in range(m)]
        mb.add(verts, faces)
    return s_a


# =============================================================================
# 3. SCENE RESET
# =============================================================================
def clear_scene():
    try:
        if bpy.context.mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")
    except Exception:
        pass
    bpy.data.batch_remove(list(bpy.data.objects))
    for coll in list(bpy.data.collections):
        bpy.data.collections.remove(coll)
    for store in (bpy.data.meshes, bpy.data.materials, bpy.data.cameras,
                  bpy.data.lights, bpy.data.curves):
        if len(store):
            bpy.data.batch_remove(list(store))
    old = bpy.data.texts.get("HBC_DesignData.json")
    if old:
        bpy.data.texts.remove(old)
    try:
        bpy.data.orphans_purge(do_local_ids=True, do_linked_ids=True, do_recursive=True)
    except Exception:
        pass


# =============================================================================
# 4. MATERIALS (Revit / Navisworks-style neutral palette)
# =============================================================================
def make_material(name, rgb, alpha=1.0, rough=0.85, metal=0.0, spec=0.25):
    m = bpy.data.materials.new(name)
    if m.node_tree is None:                  # pre-5.0 compatibility
        m.use_nodes = True
    nt = m.node_tree
    bsdf = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None:
        nt.nodes.clear()
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        nt.links.new(bsdf.outputs[0], out.inputs[0])
    for key, val in (("Base Color", (*rgb, 1.0)), ("Roughness", rough), ("Metallic", metal),
                     ("Specular IOR Level", spec), ("Alpha", alpha)):
        if key in bsdf.inputs:
            bsdf.inputs[key].default_value = val
    m.diffuse_color = (*rgb, alpha)          # Solid viewport / Workbench colour
    m.roughness, m.metallic = rough, metal
    if alpha < 1.0:
        safe_set(m, "surface_render_method", "BLENDED")
        safe_set(m, "blend_method", "BLEND")
        safe_set(m, "use_transparent_shadow", True)
        safe_set(m, "show_transparent_back", False)
    return m


def build_materials():
    return {
        "STRUCT":   make_material("HBC_Concrete_Structure", (0.70, 0.70, 0.68)),
        "SLAB":     make_material("HBC_Concrete_Slab", (0.79, 0.79, 0.77)),
        "ROOF":     make_material("HBC_Roof_Membrane", (0.55, 0.56, 0.57), rough=0.9, spec=0.2),
        "CORE":     make_material("HBC_Concrete_Core", (0.61, 0.61, 0.59)),
        "FOUND":    make_material("HBC_Concrete_Foundation", (0.50, 0.50, 0.48)),
        "SHAFT":    make_material("HBC_Blockwork_ShaftWall", (0.77, 0.75, 0.70)),
        "STAIR":    make_material("HBC_Concrete_Stair", (0.66, 0.66, 0.64)),
        "GLASS":    make_material("HBC_Glazing", (0.56, 0.70, 0.78), alpha=0.22, rough=0.05, spec=0.5),
        "FRAME":    make_material("HBC_Aluminium_Mullion", (0.30, 0.33, 0.36), rough=0.35, metal=0.7, spec=0.5),
        "SPANDREL": make_material("HBC_Spandrel_Panel", (0.43, 0.47, 0.51), rough=0.45, spec=0.4),
        "GROUND":   make_material("HBC_Site_Ground", (0.86, 0.86, 0.85), rough=1.0, spec=0.1),
        "GRID":     make_material("HBC_Annotation_Grid", (0.17, 0.20, 0.25), rough=1.0, spec=0.0),
        "SIGN":     make_material("HBC_Signage", (0.11, 0.15, 0.21), rough=0.3, metal=0.5, spec=0.5),
    }


# =============================================================================
# 5. COLLECTIONS
# =============================================================================
def new_collection(name, parent, **props):
    c = bpy.data.collections.new(name)
    parent.children.link(c)
    for k, v in props.items():
        c[k] = v
    return c


def build_collections():
    root = new_collection("HORIZON_BUSINESS_CENTER", bpy.context.scene.collection,
                          BIM_Project=PROJECT_NAME, BIM_Stage="1 - Architecture & Structure")
    cols = {
        "SITE": new_collection("00_SITE_GRIDS_LEVELS", root),
        "FOUND": new_collection("01_FOUNDATIONS", root),
    }
    for i, (code, name, z, occ) in enumerate(LEVELS):
        label = f"{code}_{name.upper().replace(' - ', '_').replace(' ', '_')}"
        lc = new_collection(label, root, BIM_Level=code, BIM_Elevation=z, BIM_Occupied=occ)
        cols[code] = lc
        cols[code + "_STR"] = new_collection(f"{code}_STRUCTURE", lc)
        cols[code + "_CORE"] = new_collection(f"{code}_CORE_CIRCULATION", lc)
        cols[code + "_ENV"] = new_collection(f"{code}_ENVELOPE", lc)
    cols["REF"] = new_collection("90_SHAFTS_LIFTS_REFERENCE", root)
    cols["CAM"] = new_collection("99_CAMERAS_LIGHTS", root)
    return cols


# =============================================================================
# 6. SITE, GRIDS AND LEVEL DATUMS
# =============================================================================
def ring_mesh(cx, cy, z, r_out, r_in, seg=40):
    verts, faces = [], []
    for k in range(seg):
        a = 2 * math.pi * k / seg
        verts += [(cx + r_out * math.cos(a), cy + r_out * math.sin(a), z),
                  (cx + r_in * math.cos(a), cy + r_in * math.sin(a), z)]
    for k in range(seg):
        o0, i0 = 2 * k, 2 * k + 1
        o1, i1 = 2 * ((k + 1) % seg), 2 * ((k + 1) % seg) + 1
        faces.append((o0, o1, i1, i0))
    return verts, faces


def add_text(name, body, size, coll, mat, loc, rot, extrude=0.0):
    cu = bpy.data.curves.new(name, "FONT")
    cu.body = body
    cu.size = size
    cu.align_x, cu.align_y = "CENTER", "CENTER"
    cu.extrude = extrude
    cu.materials.append(mat)
    ob = bpy.data.objects.new(name, cu)
    ob.location, ob.rotation_euler = loc, rot
    coll.objects.link(ob)
    return ob


def build_site(M, C):
    s = 900.0
    cx, cy = BLD_X / 2, BLD_Y / 2
    verts = [(cx - s / 2, cy - s / 2, GROUND_Z), (cx + s / 2, cy - s / 2, GROUND_Z),
             (cx + s / 2, cy + s / 2, GROUND_Z), (cx - s / 2, cy + s / 2, GROUND_Z)]
    create_mesh_object("SITE_Ground_Plane", verts, [(0, 1, 2, 3)], M["GROUND"], C["SITE"],
                       bim("Site", "SITE", "GROUND"))

    zl = GROUND_Z + 0.012
    lines, bubbles = MeshBuilder(), MeshBuilder()
    hw = 0.05
    text_rot = Euler((0, 0, math.radians(45)), "XYZ")
    for name, x in zip(GRID_X_NAMES, GRID_X):                 # numbered grids (vertical in plan)
        ya, yb = -BUBBLE_GAP + BUBBLE_R, BLD_Y + BUBBLE_GAP - BUBBLE_R
        lines.add([(x - hw, ya, zl), (x + hw, ya, zl), (x + hw, yb, zl), (x - hw, yb, zl)], [(0, 1, 2, 3)])
        for by in (-BUBBLE_GAP, BLD_Y + BUBBLE_GAP):
            bubbles.add(*ring_mesh(x, by, zl, BUBBLE_R, BUBBLE_R - 0.12))
            add_text(f"GRID_Label_{name}_{'S' if by < 0 else 'N'}", name, 1.5, C["SITE"], M["GRID"],
                     (x, by, zl + 0.002), text_rot)
    for name, y in zip(GRID_Y_NAMES, GRID_Y):                 # lettered grids (horizontal in plan)
        xa, xb = -BUBBLE_GAP + BUBBLE_R, BLD_X + BUBBLE_GAP - BUBBLE_R
        lines.add([(xa, y - hw, zl), (xb, y - hw, zl), (xb, y + hw, zl), (xa, y + hw, zl)], [(0, 1, 2, 3)])
        for bx in (-BUBBLE_GAP, BLD_X + BUBBLE_GAP):
            bubbles.add(*ring_mesh(bx, y, zl, BUBBLE_R, BUBBLE_R - 0.12))
            add_text(f"GRID_Label_{name}_{'W' if bx < 0 else 'E'}", name, 1.5, C["SITE"], M["GRID"],
                     (bx, y, zl + 0.002), text_rot)
    lines.build("GRID_Lines_8.4m", M["GRID"], C["SITE"], bim("Grid", "SITE", "8.4 x 8.4 m"))
    bubbles.build("GRID_Bubbles", M["GRID"], C["SITE"], bim("Grid", "SITE", "Bubbles"))

    for code, name, z, occ in LEVELS:                         # level datums (viewport only)
        e = bpy.data.objects.new(f"LEVEL_{code}_EL_{z:+.2f}m", None)
        e.empty_display_type, e.empty_display_size = "PLAIN_AXES", 1.5
        e.location = (-BUBBLE_GAP, -BUBBLE_GAP, z)
        e["BIM_Level"], e["BIM_Name"], e["BIM_Elevation"], e["BIM_Occupied"] = code, name, z, occ
        C["SITE"].objects.link(e)


# =============================================================================
# 7. FOUNDATIONS
# =============================================================================
def column_points():
    pts = []
    for i, x in enumerate(GRID_X):
        for j, y in enumerate(GRID_Y):
            if in_footprint(x, y) and not in_core(x, y):
                pts.append((i, j, x, y))
    return pts


def beam_segments():
    """Grid-line beam segments inside the H that do not lie within the core."""
    segs = []
    for j, y in enumerate(GRID_Y):                            # along X
        for i in range(len(GRID_X) - 1):
            xa, xb = GRID_X[i], GRID_X[i + 1]
            if in_footprint((xa + xb) / 2, y) and not in_core((xa + xb) / 2, y):
                segs.append(("X", f"{GRID_Y_NAMES[j]}/{GRID_X_NAMES[i]}-{GRID_X_NAMES[i + 1]}",
                             (xa, y), (xb, y)))
    for i, x in enumerate(GRID_X):                            # along Y
        for j in range(len(GRID_Y) - 1):
            ya, yb = GRID_Y[j], GRID_Y[j + 1]
            if in_footprint(x, (ya + yb) / 2) and not in_core(x, (ya + yb) / 2):
                segs.append(("Y", f"{GRID_X_NAMES[i]}/{GRID_Y_NAMES[j]}-{GRID_Y_NAMES[j + 1]}",
                             (x, ya), (x, yb)))
    return segs


def beam_box(axis, p0, p1, trim, width, z0, z1):
    """Beam between two grid nodes, trimmed at column faces or core faces."""
    if axis == "X":
        xa, xb, y = p0[0], p1[0], p0[1]
        xa = CORE_OUT[1] if in_core(xa, y) else xa + trim
        xb = CORE_OUT[0] if in_core(xb, y) else xb - trim
        return (xa, xb, y - width / 2, y + width / 2, z0, z1)
    x, ya, yb = p0[0], p0[1], p1[1]
    ya = CORE_OUT[3] if in_core(x, ya) else ya + trim
    yb = CORE_OUT[2] if in_core(x, yb) else yb - trim
    return (x - width / 2, x + width / 2, ya, yb, z0, z1)


def build_foundations(M, C):
    coll = C["FOUND"]
    for i, j, x, y in column_points():
        mark = f"{GRID_Y_NAMES[j]}-{GRID_X_NAMES[i]}"
        mb = MeshBuilder()
        h = FOOTING_SIZE / 2
        mb.box(x - h, x + h, y - h, y + h, FOUND_BOT, RAFT_TOP)
        p = PEDESTAL / 2
        mb.box(x - p, x + p, y - p, y + p, RAFT_TOP, -GROUND_SLAB_T)
        mb.build(f"FND_PadFooting_{mark}", M["FOUND"], coll,
                 bim("Structural Foundation", "FOUNDATION", f"F-{mark}",
                     Size=f"{FOOTING_SIZE}x{FOOTING_SIZE}x{FOOTING_T} + pedestal {PEDESTAL}"))
    for axis, mark, p0, p1 in beam_segments():
        b = beam_box(axis, p0, p1, PEDESTAL / 2, TIE_W, TIE_BOT, TIE_TOP)
        mb = MeshBuilder()
        mb.box(*b)
        mb.build(f"FND_TieBeam_{mark}", M["FOUND"], coll,
                 bim("Structural Foundation", "FOUNDATION", f"TB-{mark}", Size="400x600"))
    m = 0.5
    mb = MeshBuilder()
    mb.box(CORE_OUT[0] - m, CORE_OUT[1] + m, CORE_OUT[2] - m, CORE_OUT[3] + m, FOUND_BOT, RAFT_TOP)
    mb.build("FND_Raft_CentralCore", M["FOUND"], coll,
             bim("Structural Foundation", "FOUNDATION", "RAFT-CORE", Thickness=FOOTING_T))
    for tag, mx, my, _, _ in WING_TIPS:
        mb = MeshBuilder()
        mb.box(*map_box(WT_RAFT + (FOUND_BOT, RAFT_TOP), mirror_fn(mx, my)))
        mb.build(f"FND_Raft_WingCore_{tag}", M["FOUND"], coll,
                 bim("Structural Foundation", "FOUNDATION", f"RAFT-{tag}", Thickness=FOOTING_T))


# =============================================================================
# 8. STRUCTURE PER LEVEL: slabs, beams, columns, parapet
# =============================================================================
SLAB_RECTS = [
    (WING_W[0] - EDGE, WING_W[1] + EDGE, WING_W[2] - EDGE, WING_W[3] + EDGE),
    (WING_E[0] - EDGE, WING_E[1] + EDGE, WING_E[2] - EDGE, WING_E[3] + EDGE),
    (LINK[0] + EDGE, LINK[1] - EDGE, LINK[2] - EDGE, LINK[3] + EDGE),
]


def slab_openings():
    holes = [CORE_OUT]
    for _, mx, my, _, _ in WING_TIPS:
        xf = mirror_fn(mx, my)
        holes += [map_box(WT_STAIR, xf), map_box(WT_RISER, xf)]
    return holes


def build_structure_level(i, M, C):
    code, name, z, _ = LEVELS[i]
    coll = C[code + "_STR"]
    t = slab_t(i)
    verts, faces = rect_union_mesh(SLAB_RECTS, slab_openings(), z - t, z)
    kind = "Slab on Grade" if i == 0 else ("Roof Slab" if code == "RF" else "Floor Slab")
    create_mesh_object(f"{code}_SLAB", verts, faces, M["ROOF" if code == "RF" else "SLAB"], coll,
                       bim("Structural Floor", code, f"{code}-SLAB", Type=kind, Thickness=t))

    if i > 0:  # framing below slab
        trim = COL_SIZE[i - 1] / 2
        for axis, mark, p0, p1 in beam_segments():
            mb = MeshBuilder()
            mb.box(*beam_box(axis, p0, p1, trim, BEAM_W, z - BEAM_D, z - t))
            mb.build(f"{code}_BEAM_{mark}", M["STRUCT"], coll,
                     bim("Structural Framing", code, f"B-{mark}", Size="400x700"))

    if i < N_OCC:  # columns up to the underside of the next slab
        c = COL_SIZE[i] / 2
        z_top = Z[i + 1] - SLAB_T
        for gi, gj, x, y in column_points():
            mark = f"{GRID_Y_NAMES[gj]}-{GRID_X_NAMES[gi]}"
            mb = MeshBuilder()
            mb.box(x - c, x + c, y - c, y + c, z, z_top)
            mb.build(f"{code}_COL_{mark}", M["STRUCT"], coll,
                     bim("Structural Column", code, f"C-{mark}",
                         Size=f"{int(COL_SIZE[i] * 1000)}x{int(COL_SIZE[i] * 1000)}"))

    if code == "RF":
        mb = MeshBuilder()
        for seg in facade_segments():
            mb.box(*seg_box(seg, (-PARAPET_T, 0.0), ROOF_Z, ROOF_Z + PARAPET_H))
        mb.build("RF_PARAPET", M["STRUCT"], coll, bim("Wall", code, "PARAPET", Height=PARAPET_H))


# =============================================================================
# 9. CENTRAL CORE (walls, partitions, lobby slab, stairs S1/S2)
# =============================================================================
def duct_zone(i):
    """Builder's-work openings for ducts/pipes in the ceiling void."""
    if LEVELS[i][0] == "RF":
        return ROOF_Z + 0.60, ROOF_Z + 1.80
    top = Z[i + 1] - SLAB_T - 0.10
    return top - 0.70, top


def build_core_level(i, M, C, stair_state):
    code, _, z, _ = LEVELS[i]
    coll = C[code + "_CORE"]
    is_roof = code == "RF"
    zb = RAFT_TOP if i == 0 else z
    zt = (CORE_TOP - ROOF_CAP_T) if is_roof else top_of(i)
    d0, d1 = duct_zone(i)
    lobby_h = 3.2 if i == 0 else 2.8
    V = lambda v: CY0 + v

    west, east = [], []
    west.append((V(0.95), V(2.15), z, z + 2.2))                 # S1 door (roof access on RF)
    east.append((V(15.65), V(16.85), z, z + 2.2))               # S2 door (roof access on RF)
    west.append((V(3.40), V(4.60), d0, d1))                     # HVAC-W branch opening
    east.append((V(3.40), V(4.60), d0, d1))                     # HVAC-E branch opening
    if not is_roof:
        for side in (west, east):
            side.append((V(7.50), V(10.30), z, z + lobby_h))    # lift lobby
            side.append((V(13.20), V(14.40), d0, d1))           # PLB branch opening
        west.append((V(15.80), V(16.70), z, z + 2.1))           # ICT riser door
        east.append((V(1.10), V(2.00), z, z + 2.1))             # ELEC riser door

    walls = MeshBuilder()
    x0, x1, y0, y1 = CORE_OUT
    walls.boxes(wall_boxes("Y", y0, y1, x0, x0 + CORE_T, zb, zt, west))
    walls.boxes(wall_boxes("Y", y0, y1, x1 - CORE_T, x1, zb, zt, east))
    walls.boxes(wall_boxes("X", x0 + CORE_T, x1 - CORE_T, y0, y0 + CORE_T, zb, zt))
    walls.boxes(wall_boxes("X", x0 + CORE_T, x1 - CORE_T, y1 - CORE_T, y1, zb, zt))
    walls.build(f"{code}_CORE_Walls", M["CORE"], coll,
                bim("Core Wall", code, "CORE-RC300", Thickness=CORE_T))

    part = MeshBuilder()
    for u0, u1, v0, v1 in CORE_PARTITIONS:
        part.box(*core_rect(u0, u1, v0, v1), zb, zt)
    for v0, v1 in LIFT_FRONTS:
        doors = [] if is_roof else [(CX0 + u - LIFT_DOOR_W / 2, CX0 + u + LIFT_DOOR_W / 2, z, z + LIFT_DOOR_H)
                                    for u in LIFT_DOOR_U]
        part.boxes(wall_boxes("X", CX0, CX0 + CORE_IN_W, CY0 + v0, CY0 + v1, zb, zt, doors))
    part.build(f"{code}_CORE_Shaft_Lift_Walls", M["SHAFT"], coll,
               bim("Shaft Wall", code, "SHAFT-200", Thickness=SHAFT_T))

    lob = MeshBuilder()
    lob.box(*core_rect(*CORE_ZONES["LOBBY"]), z - slab_t(i), z)
    if is_roof:
        lob.box(x0, x1, y0, y1, CORE_TOP - ROOF_CAP_T, CORE_TOP)
    lob.build(f"{code}_CORE_Lobby_Slab" + ("_and_Roof" if is_roof else ""), M["SLAB"], coll,
              bim("Structural Floor", code, "CORE-SLAB"))

    for sid, landing_min in (("S1", True), ("S2", False)):
        u0, u1, v0, v1 = CORE_ZONES[sid]
        mb = MeshBuilder()
        s_a = stair_geometry(mb, "X", CX0 + u0, CX0 + u1, CY0 + v0, CY0 + v1, landing_min, True,
                             z, (top_of(i) - z) if not is_roof else 0.0,
                             prev_landing_s=stair_state.get(sid), landing_only=is_roof)
        stair_state[sid] = s_a
        mb.build(f"{code}_STAIR_{sid}", M["STAIR"], coll,
                 bim("Stair", code, sid, Location="Central core"), recalc_normals=True)


# =============================================================================
# 10. WING-TIP SERVICE CORES (escape stair + MEP riser)
# =============================================================================
def build_wing_cores_level(i, M, C, stair_state):
    code, _, z, _ = LEVELS[i]
    coll = C[code + "_CORE"]
    is_roof = code == "RF"
    zb = RAFT_TOP if i == 0 else z
    d0, d1 = duct_zone(i) if not is_roof else (ROOF_Z + 0.35, ROOF_Z + 1.05)
    sx0, sx1, sy0, sy1 = WT_STAIR
    rx0, rx1, ry0, ry1 = WT_RISER
    T, S = STAIR_WALL_T, SHAFT_T
    st_top = (PENTHOUSE_TOP - ROOF_CAP_T) if is_roof else top_of(i)
    rs_top = (RISER_TOP - 0.20) if is_roof else top_of(i)

    for tag, mx, my, sid, rid in WING_TIPS:
        xf = mirror_fn(mx, my)
        # Stair enclosure (RC 250) with door on the interior face
        w = MeshBuilder()
        w.boxes(wall_boxes("X", sx0, sx1, sy0, sy0 + T, zb, st_top), xf)
        w.boxes(wall_boxes("X", sx0, sx1, sy1 - T, sy1, zb, st_top, [(10.2, 11.4, z, z + 2.2)]), xf)
        w.boxes(wall_boxes("Y", sy0 + T, sy1 - T, sx0, sx0 + T, zb, st_top), xf)
        w.boxes(wall_boxes("Y", sy0 + T, sy1 - T, sx1 - T, sx1, zb, st_top), xf)
        if is_roof:
            w.boxes([(sx0, sx1, sy0, sy1, PENTHOUSE_TOP - ROOF_CAP_T, PENTHOUSE_TOP)], xf)
        w.build(f"{code}_WINGCORE_{tag}_Stair_Enclosure", M["CORE"], coll,
                bim("Core Wall", code, f"{sid}-ENCL", Thickness=T))

        # Escape stair
        mb = MeshBuilder()
        s_a = stair_geometry(mb, "Y", sy0 + T, sy1 - T, sx0 + T, sx1 - T, False, True,
                             z, (top_of(i) - z) if not is_roof else 0.0,
                             prev_landing_s=stair_state.get(sid), xf=xf, landing_only=is_roof)
        stair_state[sid] = s_a
        mb.build(f"{code}_STAIR_{sid}_{tag}", M["STAIR"], coll,
                 bim("Stair", code, sid, Location=f"{tag} wing tip"), recalc_normals=True)

        # MEP riser (blockwork 200) - access door + high-level branch opening
        r = MeshBuilder()
        ops = [(12.9, 14.3, d0, d1)] + ([] if is_roof else [(13.15, 14.05, z, z + 2.1)])
        r.boxes(wall_boxes("Y", ry0, ry1, rx0, rx0 + S, zb, rs_top), xf)
        r.boxes(wall_boxes("Y", ry0, ry1, rx1 - S, rx1, zb, rs_top), xf)
        r.boxes(wall_boxes("X", rx0 + S, rx1 - S, ry0, ry0 + S, zb, rs_top), xf)
        r.boxes(wall_boxes("X", rx0 + S, rx1 - S, ry1 - S, ry1, zb, rs_top, ops), xf)
        if is_roof:
            r.boxes([(rx0, rx1, ry0, ry1, RISER_TOP - 0.20, RISER_TOP)], xf)
        r.build(f"{code}_WINGCORE_{tag}_Riser_{rid}", M["SHAFT"], coll,
                bim("Shaft Wall", code, rid, Thickness=S))


# =============================================================================
# 11. CURTAIN WALL ENVELOPE
# =============================================================================
def outline_polygon():
    wx0, wx1 = WING_W[0] - EDGE, WING_W[1] + EDGE
    ex0, ex1 = WING_E[0] - EDGE, WING_E[1] + EDGE
    y0, y1 = WING_W[2] - EDGE, WING_W[3] + EDGE
    ly0, ly1 = LINK[2] - EDGE, LINK[3] + EDGE
    return [(wx0, y0), (wx1, y0), (wx1, ly0), (ex0, ly0), (ex0, y0), (ex1, y0),
            (ex1, y1), (ex0, y1), (ex0, ly1), (wx1, ly1), (wx1, y1), (wx0, y1)]   # CCW


def facade_segments():
    """Slab-edge segments with outward normals and corner types, split at the
    exposed central core (which forms part of the link facades)."""
    pts = outline_polygon()
    n = len(pts)
    segs = []

    def cross(a, b):
        return a[0] * b[1] - a[1] * b[0]

    for k in range(n):
        p0, p1 = Vector(pts[k]), Vector(pts[(k + 1) % n])
        prv, nxt = Vector(pts[k - 1]), Vector(pts[(k + 2) % n])
        d = (p1 - p0).normalized()
        nrm = Vector((d.y, -d.x))
        c0 = "convex" if cross(p0 - prv, p1 - p0) > 0 else "concave"
        c1 = "convex" if cross(p1 - p0, nxt - p1) > 0 else "concave"
        horizontal = abs(d.y) < 1e-9
        if horizontal and CORE_OUT[2] <= p0.y <= CORE_OUT[3]:
            lo, hi = sorted((p0.x, p1.x))
            if lo < CORE_OUT[0] and hi > CORE_OUT[1]:
                cut_a, cut_b = (CORE_OUT[0], CORE_OUT[1]) if d.x > 0 else (CORE_OUT[1], CORE_OUT[0])
                segs.append((p0, Vector((cut_a, p0.y)), d, nrm, c0, "core"))
                segs.append((Vector((cut_b, p0.y)), p1, d, nrm, "core", c1))
                continue
        segs.append((p0, p1, d, nrm, c0, c1))
    return segs


def seg_box(seg, offs, z0, z1, s_range=None):
    """Axis-aligned box running along a facade segment between two outward offsets."""
    p0, p1, d, nrm, c0, c1 = seg
    o1, o2 = offs
    length = (p1 - p0).length
    ext = lambda c: o2 if c == "convex" else (-o1 if c == "concave" else 0.0)
    s0, s1 = s_range if s_range else (-ext(c0), length + ext(c1))
    a = p0 + d * s0 + nrm * o1
    b = p0 + d * s1 + nrm * o2
    return (min(a.x, b.x), max(a.x, b.x), min(a.y, b.y), max(a.y, b.y), z0, z1)


def build_envelope_level(i, M, C):
    code, _, z, _ = LEVELS[i]
    coll = C[code + "_ENV"]
    zg0 = z if i == 0 else z + CW_UPSTAND
    zg1 = Z[i + 1] - CW_SPANDREL_H
    z_top = (ROOF_Z + PARAPET_H + 0.05) if i == N_OCC - 1 else Z[i + 1] + CW_UPSTAND
    glass, frame, span = MeshBuilder(), MeshBuilder(), MeshBuilder()
    for seg in facade_segments():
        length = (seg[1] - seg[0]).length
        glass.box(*seg_box(seg, OFF_GLASS, zg0, zg1))
        span.box(*seg_box(seg, OFF_SPANDREL, zg1, z_top))
        for zt in (zg0, zg1):
            frame.box(*seg_box(seg, OFF_TRANSOM, zt - TRANSOM_H / 2, zt + TRANSOM_H / 2))
        panels = max(1, math.ceil(length / CW_MODULE - 1e-6))
        for k in range(panels + 1):
            s = length * k / panels
            frame.box(*seg_box(seg, OFF_MULLION, zg0, z_top, (s - MULLION_W / 2, s + MULLION_W / 2)))
    glass.build(f"{code}_CW_Glazing", M["GLASS"], coll, bim("Curtain Panel", code, "CW-GLASS"))
    frame.build(f"{code}_CW_Mullions_Transoms", M["FRAME"], coll,
                bim("Curtain Wall Mullion", code, "CW-FRAME", Module=CW_MODULE))
    span.build(f"{code}_CW_Spandrels", M["SPANDREL"], coll, bim("Curtain Panel", code, "CW-SPANDREL"))

    if i == 0:  # entrance canopies at the south link lobbies
        mb = MeshBuilder()
        y = LINK[2] - EDGE
        for xa, xb in ((LINK[0] + EDGE + 0.8, CORE_OUT[0] - 0.8), (CORE_OUT[1] + 0.8, LINK[1] - EDGE - 0.8)):
            mb.box(xa, xb, y - 3.2, y + 0.1, zg1, zg1 + 0.25)
        mb.build("L01_ENTRANCE_Canopies", M["SPANDREL"], coll, bim("Roof", code, "CANOPY"))


# =============================================================================
# 12. SIGNAGE + REFERENCE EMPTIES
# =============================================================================
def build_signage(M, C):
    coll = C["RF_CORE"]
    x_mid = 0.5 * (CORE_OUT[0] + CORE_OUT[1])
    face_y = CORE_OUT[2] - 0.06
    rot = Euler((math.radians(90), 0, 0), "XYZ")
    t1 = add_text("SIGN_Horizon", "HORIZON", 1.0, coll, M["SIGN"], (x_mid, face_y, 26.75), rot, 0.04)
    t2 = add_text("SIGN_BusinessCenter", "BUSINESS CENTER", 0.5, coll, M["SIGN"], (x_mid, face_y, 25.55), rot, 0.03)
    bpy.context.view_layer.update()
    for ob, width in ((t1, 7.4), (t2, 6.6)):
        if ob.dimensions.x > 0:
            ob.data.size *= width / ob.dimensions.x


def ref_box(name, coll, rect, z0, z1, props):
    e = bpy.data.objects.new(name, None)
    e.empty_display_type, e.empty_display_size = "CUBE", 1.0
    e.location = ((rect[0] + rect[1]) / 2, (rect[2] + rect[3]) / 2, (z0 + z1) / 2)
    e.scale = ((rect[1] - rect[0]) / 2, (rect[3] - rect[2]) / 2, (z1 - z0) / 2)
    for k, v in props.items():
        e[k] = v
    coll.objects.link(e)
    return e


SHAFT_SYSTEMS = {
    "HVAC-W": ("HVAC supply + return air riser (west wing)", "W"),
    "HVAC-E": ("HVAC supply + return air riser (east wing)", "E"),
    "PLB-W": ("Plumbing, drainage + fire-protection riser (west)", "W"),
    "PLB-E": ("Plumbing, drainage + fire-protection riser (east)", "E"),
    "ELEC": ("Electrical power riser", "E"),
    "ICT": ("ICT / low-voltage riser", "W"),
}


def build_references(C):
    coll = C["REF"]
    shafts, lifts = [], []
    for sid, (system, side) in SHAFT_SYSTEMS.items():
        r = core_rect(*CORE_ZONES[sid])
        ref_box(f"SHAFT_{sid}", coll, r, RAFT_TOP, CORE_TOP - ROOF_CAP_T,
                {"BIM_Category": "Shaft", "BIM_System": system, "BIM_Mark": sid, "BIM_OpenSide": side})
        shafts.append({"id": sid, "system": system, "location": "Central core", "open_side": side,
                       "bbox_xy": [round(v, 3) for v in r], "z": [RAFT_TOP, CORE_TOP - ROOF_CAP_T]})
    for tag, mx, my, _, rid in WING_TIPS:
        xf = mirror_fn(mx, my)
        T = SHAFT_T
        r = map_box((WT_RISER[0] + T, WT_RISER[1] - T, WT_RISER[2] + T, WT_RISER[3] - T), xf)
        side = "S" if my else "N"
        system = f"MEP riser {tag} wing tip (HVAC + plumbing + sprinkler)"
        ref_box(f"SHAFT_{rid}", coll, r, RAFT_TOP, RISER_TOP - 0.20,
                {"BIM_Category": "Shaft", "BIM_System": system, "BIM_Mark": rid, "BIM_OpenSide": side})
        shafts.append({"id": rid, "system": system, "location": f"{tag} wing tip", "open_side": side,
                       "bbox_xy": [round(v, 3) for v in r], "z": [RAFT_TOP, RISER_TOP - 0.20]})
    for lid in ("P1", "P2", "P3", "P4", "P5", "FF6"):
        r = core_rect(*CORE_ZONES[lid])
        kind = "Fire-fighting / goods lift" if lid == "FF6" else "Passenger lift (1600 kg)"
        ref_box(f"LIFT_{lid}", coll, r, RAFT_TOP, CORE_TOP - ROOF_CAP_T,
                {"BIM_Category": "Lift Shaft", "BIM_Type": kind, "BIM_Mark": lid})
        lifts.append({"id": lid, "type": kind, "bbox_xy": [round(v, 3) for v in r],
                      "door_side": "N" if CORE_ZONES[lid][2] < 7.5 else "S"})
    return shafts, lifts


# =============================================================================
# 13. CAMERA, LIGHTING, WORLD, RENDER, VIEWPORT
# =============================================================================
def build_camera_and_lights(C):
    coll = C["CAM"]
    target = Vector((BLD_X / 2, BLD_Y / 2, 0.0))
    rig = bpy.data.objects.new("CAM_RIG_Target", None)
    rig.empty_display_type, rig.empty_display_size = "SPHERE", 2.0
    rig.location = target
    coll.objects.link(rig)

    # True isometric (Revit default 3D view direction: from south-east)
    rot = Euler((math.radians(54.7356), 0.0, math.radians(45.0)), "XYZ")
    q = rot.to_quaternion()
    right, up, fwd = q @ Vector((1, 0, 0)), q @ Vector((0, 1, 0)), q @ Vector((0, 0, -1))
    m = BUBBLE_GAP + BUBBLE_R + 1.0
    corners = [Vector((x, y, zz)) for x in (-m, BLD_X + m) for y in (-m, BLD_Y + m)
               for zz in (FOUND_BOT, CORE_TOP)]
    pr = [(c - target).dot(right) for c in corners]
    pu = [(c - target).dot(up) for c in corners]
    res_x, res_y = 1920, 1080
    w, h = max(pr) - min(pr), max(pu) - min(pu)
    ortho = max(w, h * res_x / res_y) * 1.04
    centre = target + right * (max(pr) + min(pr)) / 2 + up * (max(pu) + min(pu)) / 2

    cam_data = bpy.data.cameras.new("CAM_Isometric_Overview")
    cam_data.type = "ORTHO"
    cam_data.ortho_scale = ortho
    cam_data.clip_start, cam_data.clip_end = 0.1, 2000.0
    cam = bpy.data.objects.new("CAM_Isometric_Overview", cam_data)
    coll.objects.link(cam)
    cam.parent = rig
    cam.location = (centre - fwd * 400.0) - target          # rig is unrotated at target
    cam.rotation_euler = rot
    bpy.context.scene.camera = cam

    def sun(name, energy, azimuth_deg, elevation_deg, angle_deg, shadow):
        ld = bpy.data.lights.new(name, "SUN")
        ld.energy = energy
        ld.angle = math.radians(angle_deg)
        ld.use_shadow = shadow
        ld.color = (1.0, 0.985, 0.96) if shadow else (0.93, 0.96, 1.0)
        ob = bpy.data.objects.new(name, ld)
        az, el = math.radians(azimuth_deg), math.radians(elevation_deg)
        to_sun = Vector((math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el)))
        ob.rotation_euler = (-to_sun).to_track_quat("-Z", "Y").to_euler()
        ob.location = target + to_sun * 120.0
        coll.objects.link(ob)
        return ob

    sun("LIGHT_Sun_Key", 2.2, 205.0, 48.0, 1.5, True)        # from SSW: crisp shadows
    sun("LIGHT_Sun_Fill", 0.45, 95.0, 28.0, 10.0, False)       # soft fill on east faces
    return cam


def setup_world_and_render():
    scene = bpy.context.scene
    world = bpy.data.worlds.get("HBC_World") or bpy.data.worlds.new("HBC_World")
    if world.node_tree is None:
        world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    bg = nt.nodes.new("ShaderNodeBackground")
    out = nt.nodes.new("ShaderNodeOutputWorld")
    bg.inputs["Color"].default_value = (0.80, 0.82, 0.85, 1.0)
    bg.inputs["Strength"].default_value = 0.40
    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])
    world.color = (0.80, 0.82, 0.85)
    scene.world = world

    engines = {"EEVEE": ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT"),
               "WORKBENCH": ("BLENDER_WORKBENCH",), "CYCLES": ("CYCLES",)}
    for eng in engines.get(RENDER_ENGINE.upper(), ("BLENDER_EEVEE",)):
        if safe_set(scene.render, "engine", eng):
            break

    r = scene.render
    r.resolution_x, r.resolution_y, r.resolution_percentage = 1920, 1080, 100
    r.fps = FPS
    scene.frame_start, scene.frame_end = 1, FPS * DURATION_S
    scene.frame_current = 1
    safe_set(r, "film_transparent", False)
    safe_set(r, "use_freestyle", False)

    ee = scene.eevee
    safe_set(ee, "taa_render_samples", 64)
    safe_set(ee, "taa_samples", 16)
    safe_set(ee, "use_shadows", True)
    safe_set(ee, "use_raytracing", True)
    safe_set(ee, "use_fast_gi", True)
    safe_set(ee, "shadow_resolution_scale", 1.0)
    if RENDER_ENGINE.upper() == "CYCLES":
        safe_set(scene.cycles, "samples", 128)
        safe_set(scene.cycles, "use_denoising", True)

    sh = scene.display.shading                       # Workbench render = Navisworks look
    for attr, val in (("light", "STUDIO"), ("color_type", "MATERIAL"), ("show_cavity", True),
                      ("cavity_type", "BOTH"), ("show_object_outline", True),
                      ("show_shadows", True), ("shadow_intensity", 0.35),
                      ("show_specular_highlight", False)):
        safe_set(sh, attr, val)

    vs = scene.view_settings
    safe_set(vs, "view_transform", "Standard")
    safe_set(vs, "exposure", 0.0)
    safe_set(vs, "gamma", 1.0)
    us = scene.unit_settings
    us.system, us.scale_length = "METRIC", 1.0
    safe_set(us, "length_unit", "METERS")


def setup_viewports():
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type != "VIEW_3D":
                continue
            for space in area.spaces:
                if space.type != "VIEW_3D":
                    continue
                space.clip_start, space.clip_end = 0.1, 3000.0
                shd = space.shading
                for attr, val in (("type", "SOLID"), ("light", "STUDIO"), ("color_type", "MATERIAL"),
                                  ("show_cavity", True), ("cavity_type", "BOTH"),
                                  ("show_object_outline", True), ("show_specular_highlight", False),
                                  ("background_type", "WORLD")):
                    safe_set(shd, attr, val)
                safe_set(space.overlay, "show_floor", False)
                safe_set(space.overlay, "show_axis_x", False)
                safe_set(space.overlay, "show_axis_y", False)
                if space.region_3d is not None:
                    space.region_3d.view_perspective = "CAMERA"


# =============================================================================
# 14. DESIGN DATA FOR LATER STAGES
# =============================================================================
def floor_area():
    """Gross floor area per storey (slab-edge outline; rectangles do not overlap)."""
    return sum((r[1] - r[0]) * (r[3] - r[2]) for r in SLAB_RECTS)


def write_design_data(shafts, lifts):
    gfa_floor = floor_area()
    data = {
        "project": PROJECT_NAME, "stage": 1, "units": "metres", "blender": bpy.app.version_string,
        "grid": {"bay": BAY, "x": dict(zip(GRID_X_NAMES, GRID_X)), "y": dict(zip(GRID_Y_NAMES, GRID_Y))},
        "levels": [{"code": c, "name": n, "elevation": z, "occupied": o,
                    "floor_to_floor": round(top_of(i) - z, 3) if o else None}
                   for i, (c, n, z, o) in enumerate(LEVELS)],
        "footprint_grid_rects": {"west_wing": WING_W, "east_wing": WING_E, "link": LINK},
        "slab_edge_offset": EDGE, "slab_outline": outline_polygon(),
        "structure": {"slab_t": SLAB_T, "ground_slab_t": GROUND_SLAB_T, "beam": [BEAM_W, BEAM_D],
                      "columns_by_level": dict(zip([lv[0] for lv in LEVELS[:N_OCC]], COL_SIZE)),
                      "core_wall_t": CORE_T, "foundation_bottom": FOUND_BOT, "raft_top": RAFT_TOP},
        "ceiling_void": {"clear_height_typical": 2.80,
                         "service_zone_note": "ducts/pipes between ceiling and slab soffit; "
                                              "beams 700 deep on grid lines"},
        "core": {"outer_bbox_xy": CORE_OUT, "inner_origin": [CX0, CY0],
                 "zones_local_uv": CORE_ZONES, "top": CORE_TOP},
        "wing_cores": [{"tag": t, "stair": s, "riser": r,
                        "stair_bbox": map_box(WT_STAIR, mirror_fn(mx, my)),
                        "riser_bbox": map_box(WT_RISER, mirror_fn(mx, my))}
                       for t, mx, my, s, r in WING_TIPS],
        "shafts": shafts, "lifts": lifts,
        "wall_openings_note": "high-level builder's-work openings at every level: "
                              "z = [next_slab - 1.05, next_slab - 0.35] on each riser's open side",
        "roof": {"elevation": ROOF_Z, "parapet_top": ROOF_Z + PARAPET_H},
        "gfa_per_floor_m2": round(gfa_floor, 1), "gfa_total_m2": round(gfa_floor * N_OCC, 1),
        "timeline": {"fps": FPS, "seconds": DURATION_S, "frames": FPS * DURATION_S},
    }
    txt = bpy.data.texts.new("HBC_DesignData.json")
    txt.write(json.dumps(data, indent=2))
    sc = bpy.context.scene
    sc["HBC_Project"], sc["HBC_Stage"] = PROJECT_NAME, 1
    return data


# =============================================================================
# 15. MAIN
# =============================================================================
def main():
    assert N_OCC == 6, "The brief requires exactly six occupied floors."
    clear_scene()
    M = build_materials()
    C = build_collections()
    build_site(M, C)
    build_foundations(M, C)

    stairs_core, stairs_wing = {}, {}
    for i in range(len(LEVELS)):
        build_structure_level(i, M, C)
        build_core_level(i, M, C, stairs_core)
        build_wing_cores_level(i, M, C, stairs_wing)
        if i < N_OCC:
            build_envelope_level(i, M, C)

    if ADD_SIGNAGE:
        build_signage(M, C)
    shafts, lifts = build_references(C)
    build_camera_and_lights(C)
    setup_world_and_render()
    setup_viewports()
    data = write_design_data(shafts, lifts)

    n_obj = len(bpy.data.objects)
    print("=" * 72)
    print(f" {PROJECT_NAME} - Stage 1 model generated (Blender {bpy.app.version_string})")
    print(f" Occupied floors : {N_OCC}   Roof +{ROOF_Z:.2f} m   Core top +{CORE_TOP:.2f} m")
    print(f" Grid            : {len(GRID_X)} x {len(GRID_Y)} lines @ {BAY} m  ->  {BLD_X} x {BLD_Y} m")
    print(f" GFA             : {data['gfa_per_floor_m2']} m2/floor, {data['gfa_total_m2']} m2 total")
    print(f" Columns / floor : {len(column_points())}   Beams / floor: {len(beam_segments())}")
    print(f" Objects         : {n_obj}   Render engine: {bpy.context.scene.render.engine}")
    print("=" * 72)


main()
