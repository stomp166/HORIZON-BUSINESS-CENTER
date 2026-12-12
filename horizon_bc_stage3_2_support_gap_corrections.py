"""
HORIZON BUSINESS CENTER - STAGE 3.2 - SUPPORT GAP CORRECTIONS (PACKERS / CRADLES)
================================================================================
AI-assisted engineering demonstration model - NOT a construction design.

Continues the Stage 3.1 model (HORIZON_BC_STAGE_03_1.blend). Nothing of Stage 1,
Stage 2 / 2.1, Stage 3 or Stage 3.1 is edited: objects, meshes, materials,
cameras, element IDs, text blocks and the REV0-REV6 correction history stay
exactly as they are. Everything added here is tagged HBC_Stage = 3.2, lives in
the HYD_32_* and HYD_85..87 collections and in the HBC_S32_* text blocks.

What the stage does (option A of observation S31-OBS-001, chosen by the client)
------------------------------------------------------------------------------
1. Re-runs the Stage 3.1 support load-path check (S31.load_path_check, loaded
   from the unmodified Stage 3.1 script) on the saved REV6 meshes and requires
   that it reproduces S31-OBS-001 exactly (6854 support-pipe contacts, 5686 air
   gaps > 1 mm, identical per-support register). The check is adopted as rule
   H10 "support load path" (criterion unchanged: air <= 1 mm).
2. Designs, for every gap, a galvanised steel packer that fills the measured air
   layer without touching any existing element:
     - flat packer between saddle and channel / arm (steel on steel),
     - cradle packer between the insulation and the saddle or the support steel,
       its top following the insulation polygon of the carried pipe (taken from
       the pipe mesh itself),
   sized from the longest / widest candidate that passes every test: full
   bearing of the bottom face and full contact of the top face at 9 probe points
   (tolerance 0.2 mm), no penetration deeper than 0.2 mm into anything (Stage 1
   structure incl. proposed openings, active ductwork, every hydronic element
   incl. the carried pipe and its own support, reserved zones, other packers).
   Two overlapping duplicate Stage 3 roof stands share one cradle centred
   between them that bears fully on both (observation S32-OBS-001 - removal of
   a duplicate needs a Stage 3 element change and your approval). Other
   pre-existing support-vs-support intersections are reported, not changed
   (observation S32-OBS-002).
3. REV7 = REV6 + packer sets (one object / element per support). Re-check on the
   created Blender meshes: H10 with the Stage 3.1 algorithm (interval form of
   the same vertical scan, proven identical on all REV6 pairs) and, as a cross
   check, the unmodified Stage 3.1 ray scan; contact probes; hard clash,
   containment and 25 mm soft clearance (Stage 3 rule H3 convention);
   support-vs-support overlap; bearing pressure and added dead load.
4. Writes updated reports, red / green markers in their own collections (hidden
   by default for clean renders) and a detail camera. The 28 proposed openings
   stay PROPOSED - REQUIRE STRUCTURAL ENGINEER APPROVAL and the 96 M10 anchors of
   the Stage 3.1 hangers stay TO BE CONFIRMED.

Run (Blender 5.3.1):
    blender -b HORIZON_BC_STAGE_03_1.blend -P horizon_bc_stage3_2_support_gap_corrections.py
    blender -b -P horizon_bc_stage3_2_support_gap_corrections.py -- --in HORIZON_BC_STAGE_03_1.blend
            [--out HORIZON_BC_STAGE_03_2.blend] [--reports <dir>] [--s31 <Stage 3.1 script>] [--s3 <Stage 3 script>]
The Stage 3.1 and Stage 3 scripts must be next to this script, next to the .blend
or given with --s31 / --s3. Re-running on a Stage 3.2 file rolls the previous
Stage 3.2 run back first and rebuilds it identically.
This script never renders while building. Local renders (no rebuild, the .blend is
not modified), all issue markers hidden:
    blender -b HORIZON_BC_STAGE_03_2.blend -P horizon_bc_stage3_2_support_gap_corrections.py -- --render-only
            [--samples N] [--res 1920x1080] [--views building,floor_L03,s32_packer_L03,...] [--dry-run]
"""

import bpy
import math
import json
import os
import re
import sys
import time
import hashlib
import importlib.util
from collections import Counter, defaultdict, OrderedDict
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from bpy_extras.object_utils import world_to_camera_view

try:
    import numpy as np
except ImportError:                      # pragma: no cover - numpy ships with Blender
    np = None

# =============================================================================
# 0. CONFIGURATION
# =============================================================================
STAGE = 3.2
S31_SCRIPT = "horizon_bc_stage3_1_heating_cooling_corrections.py"
S3_SCRIPT = "horizon_bc_stage3_heating_cooling.py"
DEFAULT_IN = "HORIZON_BC_STAGE_03_1.blend"
DEFAULT_OUT = "HORIZON_BC_STAGE_03_2.blend"
REPORT_DIR = "HBC_Stage3_2_Reports"
ARCHIVE_DIR = "Stage3_1_REV6_archive"
LOG = "[S32]"

TXT32 = OrderedDict([
    ("elements", "HBC_S32_HeatingCooling_Elements.json"),
    ("quantities", "HBC_S32_HeatingCooling_Quantities.json"),
    ("corrections", "HBC_S32_HeatingCooling_Corrections.json"),
    ("report", "HBC_S32_HeatingCooling_ValidationReport.txt"),
])
OUT_FILES = OrderedDict([                # updated deliverables on disk (same names as Stage 3 / 3.1)
    ("elements", "HBC_HeatingCooling_Elements.json"),
    ("quantities", "HBC_HeatingCooling_Quantities.json"),
    ("corrections", "HBC_HeatingCooling_Corrections.json"),
    ("report", "HBC_HeatingCooling_ValidationReport.txt"),
])
COLL32 = OrderedDict([
    ("ROOT", "HYD_32_STAGE3_2_SUPPORT_PACKERS"),
    ("VIEW", "HYD_32_VIEWS"),
    ("OPEN", "HYD_85_S32_GAPS_OPEN_REV6"),
    ("RESOLVED", "HYD_86_S32_GAPS_RESOLVED_REV7"),
    ("UNRESOLVED", "HYD_87_S32_GAPS_UNRESOLVED_REV7"),
])
PACKER_COLL = "HYD_32_{code}_SUPPORT_PACKERS"
PACKER_RE = r"^HYD_32_[A-Z0-9]+_SUPPORT_PACKERS$"
STATUS_ANCHORS = "TO BE CONFIRMED - ANCHOR SUBMITTAL AND STRUCTURAL ENGINEER ACCEPTANCE"
STATUS_ANCHORS_UK = "потребує підтвердження (анкерні кріплення)"

# rule H10 (= Stage 3.1 load-path check, unchanged thresholds)
H10 = OrderedDict(
    name="Support load path", unit="m",
    criterion="vertical air between the insulation underside and the support steel <= 0.001 m for every horizontal "
              "pipe crossing a trapeze, wall / parapet bracket or roof / header stand (best of the three Stage 3.1 scan "
              "positions: support centre and +/- 20 mm along the pipe); steel deeper than 60 mm below = another "
              "bundle's support; clevis hangers and riser clamps enclose the pipe (continuous by construction)",
    basis="Stage 3.1 independent check S31-OBS-001 adopted as a rule in Stage 3.2 (a pipe must bear on its support); "
          "algorithm S31.load_path_check, thresholds LP_GAP = 1 mm, LP_REACH = 60 mm unchanged")

# packer design
PK_TL = (0.045, 0.030, 0.020, 0.015, 0.010)   # half length along the pipe (m), longest tried first
PK_WN = (0.60, 0.45, 0.30)                     # half width / insulation radius, widest tried first
PK_MIN_H = 0.0002        # an air layer thinner than 0.2 mm needs no packer
PK_MIN_LEN = 0.016       # shortest cradle where a pipe segment end clips it (m)
PK_END_MARGIN = 0.002    # cradle clear of the end of its pipe segment (m)
TOL = 0.0002             # face-to-face contact tolerance (m)
INSET = 0.0002           # clash body: every face 0.2 mm inside (contact faces are coincident by design)
EDGE = 0.0005            # probes 0.5 mm inside the footprint edges
PROFILE_TOL = 0.00005    # insulation polygon from the pipe mesh vs the scanned underside (m)
IV_EPS = 1e-5            # interval scan: solids closer than 10 um are adjacent (coincident faces)
SEP = 2e-6               # cross-check representation for the unmodified Stage 3.1 ray scan (see report)
CLEARANCE = 0.025        # Stage 3 H3 soft clearance
STEEL_RHO = 7850.0
STEEL_FY_MPA = 235.0     # S235 / galvanised packer plate
INSERT_BEARING_KPA = 600.0   # ASSUMPTION: allowable bearing stress of the load-bearing insulation insert at supports
PACKER_TYPE = "Support Packer Set (galvanised steel flat packers / cradles)"
PACKER_SIZE = "galvanised steel, fitted to the measured air gap"

S3 = None                # Stage 3 module (loaded at run time)
S31 = None               # Stage 3.1 module (loaded at run time)
ORIG_TRI = ORIG_AIR = None
DOWN = Vector((0.0, 0.0, -1.0))
UP = Vector((0.0, 0.0, 1.0))


def log(msg):
    print(f"{LOG} {msg}", flush=True)


# =============================================================================
# 1. MODULES (unmodified Stage 3.1 and Stage 3 scripts)
# =============================================================================
def script_dir():
    f = globals().get("__file__")
    if f and os.path.isfile(f):
        return os.path.dirname(os.path.abspath(f))
    return None


def sha1_file(p):
    with open(p, "rb") as fh:
        return hashlib.sha1(fh.read()).hexdigest()


def load_modules(a):
    global S3, S31, ORIG_TRI, ORIG_AIR
    cands = [os.path.abspath(a["s31"])] if a.get("s31") else []
    for d in (script_dir(), os.path.dirname(bpy.data.filepath) if bpy.data.filepath else None, os.getcwd()):
        if d:
            cands.append(os.path.join(d, S31_SCRIPT))
    p31 = next((p for p in cands if os.path.isfile(p)), None)
    if p31 is None:
        raise RuntimeError(f"{S31_SCRIPT} not found (looked in: {', '.join(cands)}); pass --s31 <path>")
    spec = importlib.util.spec_from_file_location("hbc_stage3_1", p31)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)                 # __name__ != "__main__": the Stage 3.1 build does not run
    S31 = mod
    S3, s3_path, s3_sha = S31.load_stage3(a.get("s3"))
    S31.S3 = S3
    ORIG_TRI, ORIG_AIR = S31._tri_bvh, S31._air_to_steel
    return p31, sha1_file(p31), s3_path, s3_sha


def is32(v):
    return isinstance(v, (int, float)) and abs(float(v) - STAGE) < 1e-6


def is31(v):
    return isinstance(v, (int, float)) and abs(float(v) - 3.1) < 1e-6


# =============================================================================
# 2. ROLLBACK (re-run safety) AND COLLECTIONS
# =============================================================================
def coll32_names():
    names = set(COLL32.values())
    root = bpy.data.collections.get(COLL32["ROOT"])
    if root:
        names |= {c.name for c in root.children_recursive}
    names |= {c.name for c in bpy.data.collections if re.match(PACKER_RE, c.name)}
    return names


def own32_objects():
    names = {ob.name for ob in bpy.data.objects if is32(ob.get("HBC_Stage"))}
    for cn in coll32_names():
        c = bpy.data.collections.get(cn)
        if c:
            names |= {ob.name for ob in c.all_objects}
    return names


def rollback32():
    """Remove a previous Stage 3.2 run completely and restore what it changed (marker visibility, HBC_Stage)."""
    sc = bpy.context.scene
    found = False
    obs_ = [bpy.data.objects[n] for n in sorted(own32_objects())]
    data = [ob.data for ob in obs_ if ob.data is not None]
    if obs_:
        bpy.data.batch_remove(obs_)
        found = True
    for cn in sorted(coll32_names()):
        c = bpy.data.collections.get(cn)
        if c:
            bpy.data.collections.remove(c)
            found = True
    for t in [t for t in bpy.data.texts if t.name.startswith("HBC_S32_")]:
        bpy.data.texts.remove(t)
        found = True
    orphans = {d.name: d for d in data if d.users == 0}
    for store in (bpy.data.meshes, bpy.data.cameras):
        for d in store:
            if d.users == 0 and d.name.startswith(("HYD_S32_", "CAM_HYD_S32_")):
                orphans[d.name] = d
    if orphans:
        bpy.data.batch_remove(list(orphans.values()))
    prev = sc.get("HBC_S32_prev_visibility")
    if prev:
        for name, state in json.loads(prev).items():
            lc = S3.find_lc(bpy.context.view_layer.layer_collection, name)
            if lc is not None:
                lc.exclude = bool(state)
        found = True
    if "HBC_S32_prev_stage" in sc:
        sc["HBC_Stage"] = sc["HBC_S32_prev_stage"]
        found = True
    for k in [k for k in sc.keys() if k.startswith("HBC_S32_")]:
        del sc[k]
    return found


def marker_collections_all():
    """Every red / green issue-marker collection of Stage 2 / 2.1 / 3 / 3.1 / 3.2."""
    out = S31.marker_collections() + [S31.COLL31[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED")]
    out += [COLL32[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED")]
    return [n for n in out if bpy.data.collections.get(n)]


def build_collections32(levels):
    root = bpy.data.collections[S3.ROOT]
    C = {"ROOT": S3.coll_get(COLL32["ROOT"], root)}
    for code in levels:
        C[("PK", code)] = S3.coll_get(PACKER_COLL.format(code=code), C["ROOT"])
    C["VIEW"] = S3.coll_get(COLL32["VIEW"], C["ROOT"])
    for k in ("OPEN", "RESOLVED", "UNRESOLVED"):
        C[k] = S3.coll_get(COLL32[k], root)
    return C


def make_object32(name, geo, mats, coll, props=None):
    me = S3.make_mesh(name, geo)
    for m in mats:
        me.materials.append(m)
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    ob["HBC_Stage"] = STAGE
    for k, v in (props or {}).items():
        if v is not None:
            ob[k] = v
    return ob


def marker32(name, boxes, mat, coll, props):
    geo = S3.Geo()
    for bb in boxes:
        pad = 0.10
        b = [bb[0] - pad, bb[1] - pad, bb[2] - pad, bb[3] + pad, bb[4] + pad, bb[5] + pad]
        S3.outline(geo, b, 0.05 if max(b[3] - b[0], b[4] - b[1]) > 3.0 else 0.03)
    ob = make_object32(name, geo, [mat], coll, props)
    ob.hide_render = False
    return ob.name


# =============================================================================
# 3. FULL-STATE SNAPSHOT (integrity of every earlier stage, Stage 3.1 included)
# =============================================================================
def snapshot32():
    """Stage 3.1 snapshot method (S31.object_state, rna / node-tree dumps) over everything that is not Stage 3.2."""
    t0 = time.time()
    own = own32_objects()
    own_c = coll32_names()
    cache = {}
    objs = {ob.name: S31.object_state(ob, cache) for ob in bpy.data.objects if ob.name not in own}
    colls = {}
    vl = bpy.context.view_layer.layer_collection
    for c in list(bpy.data.collections):
        if c.name in own_c:
            continue
        lc = S3.find_lc(vl, c.name)
        core = [hashlib.sha1(repr(sorted(o.name for o in c.objects if o.name not in own)).encode()).hexdigest(),
                sorted(ch.name for ch in c.children if ch.name not in own_c), c.hide_render, c.hide_viewport,
                c.hide_select, (lc.hide_viewport, lc.holdout, lc.indirect_only) if lc else None]
        colls[c.name] = {"core": hashlib.sha1(json.dumps(core).encode()).hexdigest(),
                         "exclude": lc.exclude if lc else None}
    sc = bpy.context.scene
    colls["<scene collection>"] = {"core": hashlib.sha1(json.dumps(sorted(ch.name for ch in sc.collection.children
                                                                          if ch.name not in own_c)).encode()).hexdigest(),
                                   "exclude": None}
    texts = {t.name: hashlib.sha1(t.as_string().encode()).hexdigest() for t in bpy.data.texts
             if not t.name.startswith("HBC_S32_")}
    mats = {m.name: hashlib.sha1(json.dumps([S31.rna_dump(m), S31.node_tree_dump(m.node_tree) if m.use_nodes else None],
                                            default=str).encode()).hexdigest() for m in bpy.data.materials}
    world = None
    if sc.world:
        world = hashlib.sha1(json.dumps([sc.world.name, S31.rna_dump(sc.world), S31.node_tree_dump(sc.world.node_tree)],
                                        default=str).encode()).hexdigest()
    render = hashlib.sha1(json.dumps([S31.rna_dump(sc.render), S31.rna_dump(sc.render.image_settings),
                                      S31.rna_dump(getattr(sc, "eevee", None)), S31.rna_dump(sc.view_settings),
                                      sc.display_settings.display_device, sc.frame_start, sc.frame_end],
                                     default=str).encode()).hexdigest()
    scene = {k: str(sc[k]) for k in sc.keys() if not k.startswith(("_", "HBC_S32_"))}
    dup = sorted(n for n in objs if re.search(r"\.\d{3}$", n))
    return {"objects": objs, "collections": colls, "texts": texts, "materials": mats, "world": world,
            "render": render, "scene": scene, "camera": sc.camera.name if sc.camera else None,
            "duplicate_names": dup, "seconds": round(time.time() - t0, 1),
            "counts": {"objects": len(objs), "meshes": len(cache), "materials": len(mats), "texts": len(texts),
                       "collections": len(colls)}}


def compare32(before, after, allowed_vis):
    out = S31.compare31(before, after, allowed_vis)
    res = OrderedDict()
    for k, v in out.items():
        res["objects_added_outside_stage3_2" if k == "objects_added_outside_stage3_1" else k] = v
    return res


def records_digest(elems, drop=()):
    h = hashlib.sha1()
    for e in elems:
        h.update(json.dumps({k: v for k, v in e.items() if k not in drop}, sort_keys=True).encode())
    return h.hexdigest()


# =============================================================================
# 4. SUPPORT LOAD-PATH SCANS (rule H10)
# =============================================================================
def skip_collections():
    return {S3.COLL[k] for k in ("REV0", "OPEN", "RESOLVED", "BWO", "UNRESOLVED", "VIEW")}


def components(ob, mat_override=None, vranges=None):
    """Connected solids of a mesh in world coordinates: [(bvh, material, lo, hi)]. vranges: keep only components
    whose first vertex lies in one of the given index ranges."""
    me = ob.data
    me.calc_loop_triangles()
    mw = ob.matrix_world
    V = [mw @ v.co for v in me.vertices]
    par = list(range(len(V)))

    def root(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i
    tris = [(tuple(t.vertices), t.material_index) for t in me.loop_triangles]
    for (a, b, c), _ in tris:
        ra = root(a)
        par[root(b)] = ra
        par[root(c)] = ra
    groups = defaultdict(list)
    for tv, m in tris:
        groups[root(tv[0])].append((tv, m))
    out = []
    for key in sorted(groups):
        g = groups[key]
        vi = sorted({i for tv, m in g for i in tv})
        if vranges is not None and not any(r0 <= vi[0] < r1 for r0, r1 in vranges):
            continue
        loc = {i: k for k, i in enumerate(vi)}
        vs = [V[i] for i in vi]
        mats = Counter(m for tv, m in g)
        lo = Vector([min(v[k] for v in vs) for k in range(3)])
        hi = Vector([max(v[k] for v in vs) for k in range(3)])
        out.append((BVHTree.FromPolygons(vs, [tuple(loc[i] for i in tv) for tv, m in g]),
                    mats.most_common(1)[0][0] if mat_override is None else mat_override, lo, hi))
    return out


def comp_interval(c, x, y):
    """Vertical extent (bottom, top, material) of one solid at (x, y), or None."""
    bvh, m, lo, hi = c
    if not (lo.x - 1e-6 <= x <= hi.x + 1e-6 and lo.y - 1e-6 <= y <= hi.y + 1e-6):
        return None
    L = hi.z - lo.z + 0.02
    h1 = bvh.ray_cast(Vector((x, y, hi.z + 0.01)), DOWN, L)
    if h1[0] is None:
        return None
    h2 = bvh.ray_cast(Vector((x, y, lo.z - 0.01)), UP, L)
    if h2[0] is None:
        return None
    return (h2[0].z, h1[0].z, m)


def air_iv(comps, x, y, z0, reach):
    """Interval form of S31._air_to_steel: walk down from z0 through the solids of the support (and its packers):
    air is counted only where no solid covers the vertical line; solids closer than IV_EPS are adjacent (coincident
    faces); stops at the first steel (material slot 0). None when no steel is reached within reach + 50 mm."""
    ivs = [iv for iv in (comp_interval(c, x, y) for c in comps) if iv is not None and iv[0] < z0 - IV_EPS]
    z, air = z0, 0.0
    for _ in range(64):
        cover = [iv for iv in ivs if iv[0] < z - IV_EPS and iv[1] >= z - IV_EPS]
        if cover:
            if any(iv[2] == 0 for iv in cover):
                return air
            z = min(iv[0] for iv in cover)
            continue
        below = [iv[1] for iv in ivs if iv[1] < z - IV_EPS]
        if not below:
            return None
        nxt = max(below)
        if z0 - nxt > reach + 0.05:
            return None
        air += z - nxt
        z = nxt
    return None


class CompSet:
    """Support (+ packers) as separate solids; ray_cast delegates to the support mesh BVH."""
    __slots__ = ("comps", "bvh")

    def __init__(self, comps, bvh):
        self.comps, self.bvh = comps, bvh

    def ray_cast(self, *a):
        return self.bvh.ray_cast(*a)


def underside(pb, x, y, z):
    """Insulation underside = last crossing below the axis (Stage 3.1 method)."""
    zb, z = None, z + 1e-4
    for _ in range(8):
        h = pb.ray_cast(Vector((x, y, z)), DOWN, 0.3)
        if h[0] is None:
            break
        zb, z = h[0].z, h[0].z - 1e-6
    return zb


def support_list(meta):
    """Supports of S31.load_path_check (same filter and order)."""
    skip = skip_collections()
    sups, typ_skip = [], Counter()
    for e in meta["elements"]:
        if e["class"] != "Pipe Support":
            continue
        ob = bpy.data.objects.get(e.get("object") or "")
        if ob is None or any(c.name in skip for c in ob.users_collection):
            continue
        if (e.get("type") or "").startswith(S31.LP_SKIP_TYPES):
            typ_skip[e["type"]] += 1
            continue
        b = ORIG_TRI(ob)
        if b:
            sups.append({"e": e, "ob": ob, "bvh": b[0], "mats": b[1], "lo": b[2], "hi": b[3]})
    return sups, typ_skip


def lp_scan(meta, sups, methods):
    """Pair enumeration of S31.load_path_check (same pipe filter, candidate test, three scan positions, reach and
    rounding) with per-pair detail, evaluated with several air functions at once (methods: name -> f(i, x, y, zb)).
    The aggregate of each method is compared with the official S31.load_path_check result."""
    skip = skip_collections()
    gh = S3.GridHash(2.0)
    for i, s in enumerate(sups):
        gh.insert(i, tuple(s["lo"]) + tuple(s["hi"]))
    pairs = []
    for e in meta["elements"]:
        if e["class"] != "Pipe" or len(e.get("path") or []) != 2:
            continue
        ob = bpy.data.objects.get(e.get("object") or "")
        if ob is None or any(c.name in skip for c in ob.users_collection):
            continue
        a, b = Vector(e["path"][0]), Vector(e["path"][1])
        if abs(a.z - b.z) > 1e-3 or (b - a).length < 0.05:
            continue
        cand = gh.query(tuple(min(a[i], b[i]) - 0.1 for i in range(3)) + tuple(max(a[i], b[i]) + 0.1 for i in range(3)))
        if not cand:
            continue
        pb = None
        d = b - a
        u = d.normalized()
        for i in sorted(cand):
            s = sups[i]
            lo, hi = s["lo"], s["hi"]
            c = Vector([(lo[k] + hi[k]) / 2 for k in range(3)])
            t = (c - a).dot(d) / d.length_squared
            if not 0.0 <= t <= 1.0:
                continue
            p = a + d * t
            if not (lo[0] - 1e-3 <= p.x <= hi[0] + 1e-3 and lo[1] - 1e-3 <= p.y <= hi[1] + 1e-3 and lo[2] < p.z):
                continue
            if pb is None:
                pb = ORIG_TRI(ob)[0]
            best = {m: None for m in methods}
            for off in (-0.02, 0.0, 0.02):
                q = p + u * off
                zb = underside(pb, q.x, q.y, q.z)
                if zb is None:
                    continue
                for m, f in methods.items():
                    g = f(i, q.x, q.y, zb)
                    if g is not None and (best[m] is None or g < best[m][0]):
                        best[m] = (g, off, zb)
            gaps = {m: (round(v[0], 4) if v is not None and v[0] <= S31.LP_REACH else None) for m, v in best.items()}
            if all(v is None for v in gaps.values()):
                continue
            pairs.append({"e": e, "se": s["e"], "i": i, "p": p, "u": u, "a": a, "b": b, "ob": ob, "pb": pb,
                          "gaps": gaps, "best": best})
    return pairs


def lp_aggregate(pairs, m):
    xs = [(x["gaps"][m], x) for x in pairs if x["gaps"][m] is not None]
    reg = defaultdict(list)
    for g, x in xs:
        reg[x["se"]["id"]].append(g)
    register = OrderedDict()
    for sid in sorted(reg):
        gl = reg[sid]
        ng = sum(1 for g in gl if g > S31.LP_GAP)
        if ng:
            register[sid] = f"{ng} of {len(gl)} pipes, max {max(gl) * 1000:.1f} mm"
    mx = max((g for g, x in xs if g > S31.LP_GAP), default=0.0)      # as S31.load_path_check: worst reported gap
    res = [g for g, x in xs if 0.0 < g <= S31.LP_GAP]
    return {"pairs": len(xs), "pairs_gap_gt_1mm": sum(1 for g, x in xs if g > S31.LP_GAP),
            "max_gap_mm": round(mx * 1000, 1), "support_register": register,
            "pairs_with_residual_air_le_1mm": len(res), "max_residual_air_mm": round(max(res, default=0.0) * 1000, 3)}


def lp_matches(official, agg):
    return all(official[k] == agg[k] for k in ("pairs", "pairs_gap_gt_1mm", "max_gap_mm")) and \
        dict(official["support_register"]) == dict(agg["support_register"])


def s31_scan_detail(bvh, mats, x, y, z0):
    """S31._air_to_steel logic with the air layers listed: [(z_top, z_bottom, above, material below)], steel top.
    above = 'INS' for the layer directly under the insulation, 'SADDLE' below a saddle / plate."""
    z, last, outside = z0, z0, True
    air, above = [], "INS"
    for _ in range(16):
        h = bvh.ray_cast(Vector((x, y, z)), DOWN, S31.LP_REACH + 0.05)
        if h[0] is None:
            return None
        if h[1].z > 0:
            if outside:
                air.append((last, h[0].z, above, mats[h[2]]))
            if mats[h[2]] == 0:
                return air, h[0].z
            outside = False
        else:
            if outside and mats[h[2]] == 0:
                return air, last
            outside, last = True, h[0].z
            above = "SADDLE"
        z = h[0].z - 1e-6
    return None


# =============================================================================
# 5. PACKER DESIGN
# =============================================================================
def interp(ring, l):
    for (l0, z0), (l1, z1) in zip(ring, ring[1:]):
        if l0 - 1e-9 <= l <= l1 + 1e-9:
            return z0 + (z1 - z0) * (l - l0) / (l1 - l0) if l1 > l0 else min(z0, z1)
    return None


def face_up(bvh, x, y, z):
    h = bvh.ray_cast(Vector((x, y, z + 0.0005)), DOWN, 0.0005 + TOL + 1e-4)
    return h[0] is not None and h[1].z > 0.5 and abs(h[0].z - z) <= TOL


def face_down(bvh, x, y, z):
    h = bvh.ray_cast(Vector((x, y, z - 0.0005)), UP, 0.0005 + TOL + 1e-4)
    return h[0] is not None and h[1].z < -0.5 and abs(h[0].z - z) <= TOL


def surf_above(bvh, x, y, z):
    h = bvh.ray_cast(Vector((x, y, z - 0.0005)), UP, 0.0005 + TOL + 1e-4)
    return h[0] is not None and abs(h[0].z - z) <= TOL


def newell(P):
    n = Vector()
    for k in range(len(P)):
        a, b = P[k], P[(k + 1) % len(P)]
        n += Vector(((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y)))
    return n


def cradle_geo(geo, q, u, nl, t0, t1, wn, z_lo, z_ax, ring, ins=0.0, mat=0):
    """Cradle packer: flat bottom at z_lo, top following the lower insulation polygon (ring) of the carried pipe,
    length t0..t1 along the pipe, half width wn. Watertight, outward normals. Returns (volume, edge height)."""
    lats = [-wn + ins] + [l for l, _ in ring if -wn + ins < l < wn - ins] + [wn - ins]
    tops = [z_ax + interp(ring, l) - ins for l in lats]
    zb = z_lo + ins
    T, B = [], []
    for l, zt in zip(lats, tops):
        rt, rb = [], []
        for t in (t0 + ins, t1 - ins):
            c = q + u * t + nl * l
            rb.append((c.x, c.y, zb))
            rt.append((c.x, c.y, zt))
        B.append(rb)
        T.append(rt)
    m = len(lats)
    vs, idx, faces = [], {}, []

    def V(kind, i, j):
        k = (kind, i, j)
        if k not in idx:
            idx[k] = len(vs)
            vs.append((T if kind == "T" else B)[i][j])
        return idx[k]

    def add(f, want):
        if newell([Vector(vs[i]) for i in f]).dot(want) < 0:
            f = f[::-1]
        faces.append(tuple(f))
    for i in range(m - 1):
        add([V("T", i, 0), V("T", i + 1, 0), V("T", i + 1, 1), V("T", i, 1)], UP)
        add([V("B", i, 0), V("B", i + 1, 0), V("B", i + 1, 1), V("B", i, 1)], DOWN)
        add([V("B", i, 0), V("B", i + 1, 0), V("T", i + 1, 0), V("T", i, 0)], -u)
        add([V("B", i, 1), V("B", i + 1, 1), V("T", i + 1, 1), V("T", i, 1)], u)
    add([V("B", 0, 0), V("B", 0, 1), V("T", 0, 1), V("T", 0, 0)], -nl)
    add([V("B", m - 1, 0), V("B", m - 1, 1), V("T", m - 1, 1), V("T", m - 1, 0)], nl)
    geo.add(vs, faces, mat)
    area = sum((tops[i] + tops[i + 1] - 2 * zb) / 2 * (lats[i + 1] - lats[i]) for i in range(m - 1))
    return area * (t1 - t0 - 2 * ins), max(tops) - zb


def flat_geo(geo, q, u, nl, t0, t1, wn, z_lo, z_hi, ins=0.0, mat=0):
    c = q + u * ((t0 + t1) / 2)
    geo.obox(Vector((c.x, c.y, (z_lo + z_hi) / 2)), u, nl, (t1 - t0) / 2 - ins, wn - ins, (z_hi - z_lo) / 2 - ins,
             mat=mat)
    return (t1 - t0) * 2 * wn * (z_hi - z_lo), z_hi - z_lo


def packer_geo(geo, pk, ins=0.0, mat=0):
    if pk["kind"] == "cradle":
        return cradle_geo(geo, pk["q"], pk["u"], pk["nl"], pk["t0"], pk["t1"], pk["wn"], pk["ll"], pk["z_ax"],
                          pk["ring"], ins, mat)
    return flat_geo(geo, pk["q"], pk["u"], pk["nl"], pk["t0"], pk["t1"], pk["wn"], pk["ll"], pk["hh"], ins, mat)


def probes(pk):
    t0, t1, wn = pk["t0"], pk["t1"], pk["wn"]
    return [(t, l) for t in (t0 + EDGE, (t0 + t1) / 2, t1 - EDGE) for l in (-wn + EDGE, 0.0, wn - EDGE)]


def probe_xy(pk, t, l):
    c = pk["q"] + pk["u"] * t + pk["nl"] * l
    return c.x, c.y


def hydronic_objects(extra_skip=()):
    """Every active hydronic mesh object (Stage 3 + Stage 3.1 hangers + reserved zones); superseded REV0 objects,
    markers, cutters and views excluded."""
    skip = skip_collections() | {S31.COLL31[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED", "VIEW")} | set(extra_skip)
    out = {}
    root = bpy.data.collections[S3.ROOT]
    for c in [root] + list(root.children_recursive):
        if c.name in skip:
            continue
        for ob in c.objects:
            if ob.type == "MESH" and len(ob.data.polygons) and not any(cc.name in skip for cc in ob.users_collection):
                out[ob.name] = ob
    return [out[k] for k in sorted(out)]


class HydIndex:
    def __init__(self, objs):
        self.objs = objs
        self.bb = [S3.world_bbox(ob) for ob in objs]
        self.gh = S3.GridHash(2.0)
        for i, bb in enumerate(self.bb):
            self.gh.insert(i, bb)
        self._bvh = {}

    def bvh(self, i):
        if i not in self._bvh:
            vs, ps = S3.mesh_world(self.objs[i], evaluated=False)
            self._bvh[i] = BVHTree.FromPolygons(vs, ps)
        return self._bvh[i]

    def query(self, bb, m=0.0):
        return [i for i in sorted(self.gh.query([bb[0] - m, bb[1] - m, bb[2] - m, bb[3] + m, bb[4] + m, bb[5] + m]))
                if S3.aabb_hit(self.bb[i], bb, m)]


class Designer:
    def __init__(self, sups, obs, hyd, overlap_of):
        self.sups, self.obs, self.hyd, self.overlap_of = sups, obs, hyd, overlap_of
        self.prof = {}
        self.placed = []                       # packer dicts in creation order
        self.pgh = S3.GridHash(1.0)
        self.flat_seen = {}
        self.gap_by = {}                       # (pipe id, support id) -> gap pair, set by the caller

    def mates(self, x, sid):
        """Gap pairs of the same pipe on supports that intersect this one (overlapping duplicate stands)."""
        pid = x["e"]["id"]
        return [self.gap_by[(pid, o)] for o in sorted(self.overlap_of.get(sid, ())) if (pid, o) in self.gap_by]

    def profile(self, ob, a, b):
        """Insulation cross-section of a straight pipe object from its own mesh: axis fitted on the end rings (the
        record path is rounded to 1 mm; flange collars lie inside the length), lower half of the outer polygon."""
        if ob.name in self.prof:
            return self.prof[ob.name]
        mw = ob.matrix_world
        vs = [mw @ v.co for v in ob.data.vertices]
        u = (b - a).normalized()
        L = (b - a).length
        ss = [(v - a).dot(u) for v in vs]
        rs = [(v - a - u * s).length for v, s in zip(vs, ss)]
        end = [(v, s, r) for v, s, r in zip(vs, ss, rs) if s < 0.001 or s > L - 0.001]
        rmx = max(r for v, s, r in end)
        A = [v for v, s, r in end if r > rmx - 0.004 and s < L / 2]
        B = [v for v, s, r in end if r > rmx - 0.004 and s >= L / 2]
        ca, cb = sum(A, Vector()) / len(A), sum(B, Vector()) / len(B)
        uf = (cb - ca).normalized()
        nl = Vector((-uf.y, uf.x, 0.0)).normalized()
        pts = []
        for v in A + B:
            w = v - ca
            w = w - uf * w.dot(uf)
            pts.append((w.dot(nl), w.z))
        rr = [math.hypot(l, z) for l, z in pts]
        ring = sorted({(round(l, 7), round(z, 7)) for l, z in pts if z < -1e-5})
        out = {"ca": ca, "cb": cb, "u": uf, "nl": nl, "r": sum(rr) / len(rr), "r_spread": max(rr) - min(rr),
               "ring": ring}
        self.prof[ob.name] = out
        return out

    def clashes(self, geo):
        vs = [Vector(v) for v in geo.v]
        bb = S3.bbox_of(vs)
        tris = []
        for f in geo.f:
            for k in range(1, len(f) - 1):
                tris.append((f[0], f[k], f[k + 1]))
        bvh = BVHTree.FromPolygons(vs, tris)
        hits = []
        for name, kind, obb, obvh, cat in self.obs.query(bb, 0.002):
            if obvh.overlap(bvh):
                hits.append(name)
        for i in self.hyd.query(bb, 0.002):
            if self.hyd.bvh(i).overlap(bvh):
                hits.append(self.hyd.objs[i].name)
        for j in sorted(self.pgh.query(bb)):
            P = self.placed[j]
            if S3.aabb_hit(P["bb"], bb, 0.0) and P["cbvh"].overlap(bvh):
                hits.append(f"packer:{P['sid']}:{P['pipe']}")
        return hits, bb, bvh

    def share(self, x, sid, s, ll, hh, kind, q0):
        """Overlapping duplicate support: an already placed packer of the same pipe on a support that overlaps
        this one is shared when it covers this position and bears fully on this support too (9 / 9 probes)."""
        if sid not in self.overlap_of:
            return None
        for P in self.placed:
            if P["pipe"] != x["e"]["id"] or P["sid"] not in self.overlap_of[sid] or P["kind"] != kind:
                continue
            if abs(P["ll"] - ll) > TOL or (kind == "flat" and abs(P["hh"] - hh) > TOL):
                continue
            t = (q0 - P["q"]).dot(P["u"])
            if not (P["t0"] + EDGE <= t <= P["t1"] - EDGE):
                continue
            if all(face_up(s["bvh"], *probe_xy(P, t_, l_), P["ll"]) for t_, l_ in probes(P)):
                return P
        return None

    def design(self, x):
        s = self.sups[x["i"]]
        e, ob, sid = x["e"], x["ob"], s["e"]["id"]
        P = self.profile(ob, x["a"], x["b"])
        u, nl, ring, rmax = P["u"], P["nl"], P["ring"], P["r"]
        q0 = P["ca"] + u * (x["p"] - P["ca"]).dot(u)
        z_ax = q0.z
        zb = underside(x["pb"], q0.x, q0.y, q0.z)
        r = s31_scan_detail(s["bvh"], s["mats"], q0.x, q0.y, zb) if zb is not None else None
        if r is None:
            return None, {"no support stack under the pipe at the support centre": 1}
        air, _ = r
        i0 = interp(ring, 0.0)
        if i0 is None or abs(z_ax + i0 - zb) > PROFILE_TOL:
            return None, {f"insulation polygon does not match the scanned underside ({abs(z_ax + (i0 or 0) - zb):.5f} m)": 1}
        # overlapping duplicate supports carrying the same pipe: one cradle centred between them first, bearing
        # fully on this support and on every duplicate (9 / 9 probes each); otherwise the support's own centre
        mates = self.mates(x, sid)
        centres = [(q0, [s])]
        if mates:
            tq = [(m["p"] - P["ca"]).dot(u) for m in mates] + [(x["p"] - P["ca"]).dot(u)]
            qc = P["ca"] + u * (sum(tq) / len(tq))
            centres = [(qc, [s] + [self.sups[m["i"]] for m in mates]), (q0, [s])]
        out = []
        for hh, ll, above, mbelow in air:
            if hh - ll < PK_MIN_H:
                continue
            kind = "cradle" if above == "INS" else "flat"
            if kind == "flat":
                k = (sid, round(q0.x, 3), round(q0.y, 3), round(hh, 4))
                if k in self.flat_seen:                     # same saddle, collinear pipe segment: one packer
                    out.append({"ref": self.flat_seen[k], "how": "same packer (collinear pipe segment on one saddle)"})
                    continue
            sh = self.share(x, sid, s, ll, hh, kind, q0)
            if sh is not None:
                out.append({"ref": sh["uid"], "how": "shared with an overlapping duplicate support"})
                continue
            ok, why = None, Counter()
            for qq, bears in centres:
                sa = (P["ca"] - qq).dot(u) + PK_END_MARGIN
                sb = (P["cb"] - qq).dot(u) - PK_END_MARGIN
                for tl in PK_TL:
                    t0, t1 = (max(-tl, sa), min(tl, sb)) if kind == "cradle" else (-tl, tl)
                    if t1 - t0 < PK_MIN_LEN:
                        why["cradle clipped by the pipe segment end"] += 1
                        continue
                    for f in PK_WN:
                        wn = f * rmax
                        pk = {"kind": kind, "q": qq, "u": u, "nl": nl, "t0": t0, "t1": t1, "wn": wn, "ll": ll, "hh": hh,
                              "z_ax": z_ax, "ring": ring}
                        pts = probes(pk)
                        if not all(face_up(b_["bvh"], *probe_xy(pk, t, l), ll) for b_ in bears for t, l in pts):
                            why["bottom face not fully bearing on the support" +
                                (" and its overlapping duplicate" if len(bears) > 1 else "")] += 1
                            continue
                        if kind == "flat":
                            top = all(face_down(s["bvh"], *probe_xy(pk, t, l), hh) for t, l in pts)
                        else:
                            top = all(surf_above(x["pb"], *probe_xy(pk, t, l), z_ax + interp(ring, l)) for t, l in pts)
                        if not top:
                            why["top face not fully in contact"] += 1
                            continue
                        g = S3.Geo()
                        packer_geo(g, pk, ins=INSET)
                        hits, bb, cb = self.clashes(g)
                        if hits:
                            for h in sorted(set(hits)):
                                why["clash with " + h] += 1
                            continue
                        pk.update(bb=bb, cbvh=cb, tl=tl, wf=f, centred_on_duplicates=len(bears) > 1)
                        ok = pk
                        break
                    if ok:
                        break
                if ok:
                    break
            if not ok:
                return None, dict(why)
            out.append({"new": ok, "above": above, "below_mat": mbelow})
        if not out:
            return None, {"no air layer thicker than 0.2 mm at the support centre": 1}
        res = []
        for o in out:
            if "new" in o:
                pk = o["new"]
                pk.update(uid=len(self.placed), sid=sid, sup_obj=s["ob"].name, pipe=e["id"], pipe_key=e["key"],
                          pipe_obj=ob.name, dn=e.get("dn"), sysc=e.get("system"), rmax=rmax, shared_by=[],
                          above=o["above"], below_mat=o["below_mat"])
                self.placed.append(pk)
                self.pgh.insert(pk["uid"], pk["bb"])
                if pk["kind"] == "flat":
                    self.flat_seen[(sid, round(q0.x, 3), round(q0.y, 3), round(pk["hh"], 4))] = pk["uid"]
                res.append({"uid": pk["uid"], "how": "new"})
            else:
                P_ = self.placed[o["ref"]]
                if o["how"].startswith("shared") and sid not in P_["shared_by"]:
                    P_["shared_by"].append(sid)
                res.append({"uid": o["ref"], "how": o["how"]})
        return res, None


# =============================================================================
# 6. REV7 CHECKS ON THE CREATED MESHES
# =============================================================================
def shrink(V, polys, d):
    """Every face plane moved d inward: per vertex least-squares solve over its distinct adjacent face normals."""
    adj = defaultdict(list)
    for poly in polys:
        n = newell([V[i] for i in poly])
        if n.length > 1e-12:
            n.normalize()
            for i in poly:
                adj[i].append(n)
    out = []
    for i, v in enumerate(V):
        ns = []
        for n in adj[i]:
            if all(n.dot(m_) < 0.99999 for m_ in ns):
                ns.append(n)
        if not ns:
            out.append(Vector(v))
            continue
        if np is not None:
            A = np.array([[n.x, n.y, n.z] for n in ns])
            dl = np.linalg.lstsq(A, -d * np.ones(len(ns)), rcond=None)[0]
            out.append(Vector(v) + Vector(dl.tolist()))
        else:
            out.append(Vector(v) - sum(ns, Vector()).normalized() * d)
    return out


def packer_mesh(ob, pk):
    """World vertices / polygons of one packer inside its packer-set object (vertex and polygon ranges)."""
    mw = ob.matrix_world
    v0, v1 = pk["vrange"]
    f0, f1 = pk["frange"]
    V = [mw @ ob.data.vertices[i].co for i in range(v0, v1)]
    polys = [tuple(i - v0 for i in ob.data.polygons[j].vertices) for j in range(f0, f1)]
    return V, polys


def check_contacts(placed, sup_by_id, pipe_bvh):
    """On the saved meshes: at 9 probe points of every packer, bottom face on the support top face (and on the
    overlapping duplicate support for a shared cradle) and top face on the insulation (cradle) or the saddle
    underside (flat packer), both within 0.2 mm."""
    res = OrderedDict(packers=0, probes=0, bottom_ok=0, top_ok=0, shared_bearing_ok=0, shared_probes=0, failed=[])
    for pk in placed:
        ob = bpy.data.objects[pk["object"]]
        comp = components(ob, mat_override=1, vranges=[pk["vrange"]])
        if len(comp) != 1:
            res["failed"].append(f"{pk['id']}: {len(comp)} solids")
            continue
        s = sup_by_id[pk["sid"]]
        nb = nt = ns = 0
        for t, l in probes(pk):
            x, y = probe_xy(pk, t, l)
            iv = comp_interval(comp[0], x, y)
            if iv is None:
                continue
            zb, zt, _ = iv
            if abs(zb - pk["ll"]) <= TOL and face_up(s["bvh"], x, y, zb):
                nb += 1
            if pk["kind"] == "flat":
                if abs(zt - pk["hh"]) <= TOL and face_down(s["bvh"], x, y, zt):
                    nt += 1
            elif abs(zt - (pk["z_ax"] + interp(pk["ring"], l))) <= TOL and surf_above(pipe_bvh(pk["pipe_obj"]), x, y, zt):
                nt += 1
            for sid2 in pk["shared_by"]:
                res["shared_probes"] += 1
                if face_up(sup_by_id[sid2]["bvh"], x, y, zb):
                    res["shared_bearing_ok"] += 1
                    ns += 1
        res["packers"] += 1
        res["probes"] += 9
        res["bottom_ok"] += nb
        res["top_ok"] += nt
        pk["contact"] = {"bottom": f"{nb}/9", "top": f"{nt}/9"}
        if pk["shared_by"]:
            pk["contact"]["shared"] = f"{ns}/{9 * len(pk['shared_by'])}"
        if nb < 9 or nt < 9 or ns < 9 * len(pk["shared_by"]):
            res["failed"].append(f"{pk['id']}: bottom {nb}/9, top {nt}/9" +
                                 (f", duplicate support {ns}/{9 * len(pk['shared_by'])}" if pk["shared_by"] else ""))
    res["summary"] = (f"{res['packers']} packers x 9 probes: bottom bearing {res['bottom_ok']}/{res['probes']}, top "
                      f"contact {res['top_ok']}/{res['probes']}; shared cradles on the duplicate support "
                      f"{res['shared_bearing_ok']}/{res['shared_probes']}; failures {len(res['failed'])}")
    return res


def interior_point(pk):
    """A point guaranteed inside the packer body: centre column (l = 0, middle of the length), half way between the
    bottom face (on the support steel) and the top face (cradle: insulation underside at l = 0; flat: saddle
    underside). The vertex centroid is not used: a cradle is thin at its centre and thick at its edges, so its
    centroid lies above the centre top face, i.e. inside the pipe insulation."""
    c = pk["q"] + pk["u"] * ((pk["t0"] + pk["t1"]) / 2)
    top = pk["z_ax"] + interp(pk["ring"], 0.0) if pk["kind"] == "cradle" else pk["hh"]
    return Vector((c.x, c.y, (pk["ll"] + top) / 2))


def check_clashes(placed, obs, hyd, rec_by_obj, runs_of_support):
    """Saved packer meshes against the evaluated Stage 1 objects (incl. proposed openings), active ductwork, every
    active hydronic object (incl. the carried pipe, its own support, Stage 3.1 hangers, reserved zones) and every
    other packer. HARD: the packer body shrunk 0.2 mm (every face) intersects anything; containment: an interior
    point of the packer (centre column, mid height) inside a solid (Stage 3 Validator.inside, ray parity +x / +y). SOFT (Stage 3 H3 convention): < 25 mm to Stage
    1, ductwork or hydronic elements other than its own support, other supports / packers and the runs carried by
    its support (a support is not a clash with what it carries)."""
    t0 = time.time()
    bodies = []
    for pk in placed:
        ob = bpy.data.objects[pk["object"]]
        V, polys = packer_mesh(ob, pk)
        S = shrink(V, polys, INSET)
        bodies.append({"pk": pk, "V": V, "polys": polys, "bvh": BVHTree.FromPolygons(V, polys),
                       "sbvh": BVHTree.FromPolygons(S, polys), "bb": S3.bbox_of(V), "sbb": S3.bbox_of(S),
                       "c": interior_point(pk)})
    gh = S3.GridHash(1.0)
    for j, b in enumerate(bodies):
        gh.insert(j, b["bb"])
    hard, cont, soft = [], [], []
    min_soft = {"S1": 9.0, "HVAC": 9.0, "HYD": 9.0}
    tested = 0
    inside = S3.Validator.inside
    for j, b in enumerate(bodies):
        pk = b["pk"]
        own_sup = {pk["sup_obj"]} | {sid_obj for sid_obj in pk.get("shared_sup_objs", [])}
        runs = runs_of_support.get(pk["sid"], set())
        cands = [(n, k, obb, ob_) for n, k, obb, ob_, cat in obs.query(b["bb"], CLEARANCE)]
        cands += [(hyd.objs[i].name, "HYD", hyd.bb[i], i) for i in hyd.query(b["bb"], CLEARANCE)]
        for name, kind, obb, ob_ in cands:
            tested += 1
            obvh = ob_ if kind != "HYD" else hyd.bvh(ob_)
            if S3.aabb_hit(b["sbb"], obb, 0.0) and b["sbvh"].overlap(obvh):
                hard.append(f"{pk['id']} x {name} ({kind})")
                continue
            if obb[0] <= b["c"].x <= obb[3] and obb[1] <= b["c"].y <= obb[4] and obb[2] <= b["c"].z <= obb[5] and \
                    inside(obvh, b["c"]):
                cont.append(f"{pk['id']} inside {name} ({kind})")
                continue
            rec = rec_by_obj.get(name) if kind == "HYD" else None
            if rec is not None:
                if name in own_sup or rec["class"] in ("Pipe Support", "Coordination Zone"):
                    continue
                if S3.run_of(rec.get("key") or "") in runs:
                    continue
            pts = b["V"] + [sum((b["V"][i] for i in p), Vector()) / len(p) for p in b["polys"]]
            dmin = 9.0
            for p in pts:
                h = obvh.find_nearest(p, CLEARANCE + 0.005)
                if h[0] is not None and h[3] < dmin:
                    dmin = h[3]
            kk = kind if kind in min_soft else "HYD"
            min_soft[kk] = min(min_soft[kk], dmin)
            if dmin < CLEARANCE:
                soft.append(f"{pk['id']} - {name} ({kind}): {dmin * 1000:.1f} mm")
        for i in sorted(gh.query(b["bb"])):                 # other packers (real bodies)
            if i == j:
                continue
            o = bodies[i]
            tested += 1
            if S3.aabb_hit(b["sbb"], o["bb"], 0.0) and b["sbvh"].overlap(o["bvh"]):
                hard.append(f"{pk['id']} x {o['pk']['id']} (packer)")
    reason = {}
    for d in hard + cont + soft:
        reason.setdefault(d.split(" ")[0], d)
        if d.endswith("(packer)"):
            reason.setdefault(d.split(" x ")[1].split(" ")[0], d)
    bad = sorted(reason)
    return OrderedDict(
        packers=len(bodies), candidate_pairs_tested=tested, hard=len(hard), containment=len(cont), soft=len(soft),
        failed_packers=bad, failed_reason=reason,
        min_clearance_to_non_exempt_m={k: (round(v, 4) if v < 9 else None) for k, v in min_soft.items()},
        detail=hard[:50] + cont[:50] + soft[:50], seconds=round(time.time() - t0, 1),
        summary=f"{len(bodies)} packers, {tested} candidate pairs: hard {len(hard)}, containment {len(cont)}, "
                f"soft (< 25 mm) {len(soft)}")


def support_overlaps(meta):
    """Support vs support (Stage 3 H3 does not test it): every active support object, incl. clevis / riser clamps
    and the Stage 3.1 hangers, against every other - surface intersection of the saved meshes."""
    skip = skip_collections()
    items = []
    for e in meta["elements"]:
        if e["class"] != "Pipe Support":
            continue
        ob = bpy.data.objects.get(e.get("object") or "")
        if ob is None or any(c.name in skip for c in ob.users_collection):
            continue
        vs, ps = S3.mesh_world(ob, evaluated=False)
        if ps:
            items.append((e, S3.bbox_of(vs), BVHTree.FromPolygons(vs, ps)))
    gh = S3.GridHash(2.0)
    for i, it in enumerate(items):
        gh.insert(i, it[1])
    pairs = []
    for i, (e, bb, bvh) in enumerate(items):
        for j in sorted(gh.query(bb)):
            if j <= i:
                continue
            e2, bb2, bvh2 = items[j]
            if S3.aabb_hit(bb, bb2, 0.0) and bvh.overlap(bvh2):
                c1 = Vector([(bb[k] + bb[k + 3]) / 2 for k in range(3)])
                c2 = Vector([(bb2[k] + bb2[k + 3]) / 2 for k in range(3)])
                pairs.append(OrderedDict(
                    a=e["id"], b=e2["id"], a_key=e.get("key"), b_key=e2.get("key"), type_a=e["type"], type_b=e2["type"],
                    centre_distance_m=round((c1 - c2).length, 4),
                    along_m=[(e.get("data") or {}).get("along_m"), (e2.get("data") or {}).get("along_m")],
                    duplicate=e["type"] == e2["type"] and (c1 - c2).length < 0.05))
    return items, pairs


# =============================================================================
# 7. VIEWS (detail camera, never rendered here) AND LOCAL RENDERS
# =============================================================================
def add_camera32(C, name, loc, target, lens):
    cam = bpy.data.cameras.new(name)
    cam.lens, cam.sensor_width, cam.clip_start, cam.clip_end = lens, 36.0, 0.02, 900.0
    ob = bpy.data.objects.new(name, cam)
    ob.location = Vector(loc)
    ob.rotation_euler = (Vector(target) - ob.location).to_track_quat("-Z", "Y").to_euler()
    ob["HBC_Stage"] = STAGE
    C["VIEW"].objects.link(ob)
    return ob


def detail_camera32(site, C, obs, hyd, placed, sets):
    """Close-up of the L03 trapeze with the most packers (cradles and flat packers): position chosen from
    candidates so that every packer is in frame and not hidden by structure, ductwork or other pipes."""
    L3 = site.lv(2)
    cand_sets = [s for s in sets if s["level"] == L3["code"] and s["support_type"].startswith("Trapeze")]
    cand_sets.sort(key=lambda s: (-len({placed[u]["kind"] for u in s["uids"]}), -len(s["uids"]), s["id"]))
    scene = bpy.context.scene
    tried = []
    for st in cand_sets[:6]:
        pks = [placed[u] for u in st["uids"]]
        pts = [Vector([(pk["bb"][k] + pk["bb"][k + 3]) / 2 for k in range(3)]) for pk in pks]
        c = sum(pts, Vector()) / len(pts)
        u = pks[0]["u"]
        nl = pks[0]["nl"]
        own = {pk["pipe_obj"] for pk in pks} | {pks[0]["sup_obj"], st["object"]}
        eye = L3["z"] + 1.70 - c.z
        for along, side, dz, lens in ((1.6, 0.5, -0.35, 35.0), (-1.6, 0.5, -0.35, 35.0), (1.6, -0.5, -0.35, 35.0),
                                      (-1.6, -0.5, -0.35, 35.0), (1.2, 0.9, -0.45, 28.0), (-1.2, -0.9, -0.45, 28.0),
                                      (2.0, 1.2, eye, 35.0), (-2.0, 1.2, eye, 35.0), (2.0, -1.2, eye, 35.0),
                                      (-2.0, -1.2, eye, 35.0), (2.2, 0.3, -0.25, 50.0), (-2.2, 0.3, -0.25, 50.0)):
            loc = c + u * along + nl * side + Vector((0, 0, dz))
            if loc.z < L3["z"] + 0.3:
                continue
            cam = add_camera32(C, "CAM_HYD_S32_tmp", loc, c, lens)
            bpy.context.view_layer.update()
            ok_frame = ok_los = 0
            for p in pts:
                v = world_to_camera_view(scene, cam, p)
                if 0.06 <= v.x <= 0.94 and 0.06 <= v.y <= 0.94 and v.z > 0:
                    ok_frame += 1
                d = p - loc
                dist = d.length
                bb = [min(loc.x, p.x), min(loc.y, p.y), min(loc.z, p.z), max(loc.x, p.x), max(loc.y, p.y), max(loc.z, p.z)]
                blocked = False
                for name, kind, obb, obvh, cat in obs.query(bb):
                    if kind == "S1" and (obb[2] > L3["zn"] + 0.05 or obb[5] < L3["z"] - 0.05):
                        continue
                    if obvh.ray_cast(loc, d.normalized(), dist - 0.03)[0] is not None:
                        blocked = True
                        break
                if not blocked:
                    for i in hyd.query(bb):
                        if hyd.objs[i].name in own:
                            continue
                        if hyd.bvh(i).ray_cast(loc, d.normalized(), dist - 0.03)[0] is not None:
                            blocked = True
                            break
                ok_los += 0 if blocked else 1
            cd = cam.data
            bpy.data.objects.remove(cam)
            bpy.data.cameras.remove(cd)
            tried.append({"support": st["support"], "location": S3.rnd(loc), "lens": lens, "in_frame": ok_frame,
                          "line_of_sight": ok_los, "points": len(pts)})
            if ok_frame == len(pts) and ok_los == len(pts):
                ob = add_camera32(C, f"CAM_HYD_S32_{L3['code']}_SupportPackers_{st['support']}", loc, c, lens)
                ob["HYD_view"] = f"s32_packer_{L3['code']}"
                ob["HYD_view_mode"] = "interior"
                ob["HYD_render_file"] = f"HBC_S32_09_{L3['code']}_SupportPackers_Detail.png"
                ob["HYD_target"] = json.dumps(S3.rnd(c))
                return ob, {"camera": ob.name, "support": st["support"], "packer_set": st["id"], "target": S3.rnd(c),
                            "tried": tried}
    return None, {"note": "no unobstructed camera position found", "tried": tried}


RENDER_JOBS32 = [("09_L03_SupportPackers_Detail", "s32_packer_L03", "interior")]


def collect_cams32():
    cams = {}
    for cn in (S3.COLL["VIEW"], S31.COLL31["VIEW"], COLL32["VIEW"]):
        c = bpy.data.collections.get(cn)
        for ob in (c.objects if c else []):
            if ob.type == "CAMERA" and "HYD_view" in ob:
                cams[ob["HYD_view"]] = ob
    return cams


def render_views32(site, cams, out_dir, samples=None, res=None, only=None, dry=False):
    """Local preview renders: Stage 3 views, the Stage 3.1 hanger detail and the Stage 3.2 packer detail; every
    issue marker hidden (clean renders); single-floor views isolate L03 incl. its hangers and packers. Visibility
    changes are temporary (Stage 3 ViewState) and restored."""
    sc = bpy.context.scene
    rs = sc.render
    saved = (sc.camera, rs.resolution_x, rs.resolution_y, rs.resolution_percentage, rs.filepath,
             rs.image_settings.file_format, sc.eevee.taa_render_samples)
    if res:
        rs.resolution_x, rs.resolution_y, rs.resolution_percentage = res[0], res[1], 100
    if samples:
        sc.eevee.taa_render_samples = samples
    rs.image_settings.file_format = "PNG"
    if not dry:
        os.makedirs(out_dir, exist_ok=True)
    s1 = [ob for ob in bpy.data.collections[S3.STAGE1_ROOT].all_objects if ob.type == "MESH"]
    keep_iso = {ob.name for ob in bpy.data.collections["00_SITE_GRIDS_LEVELS"].all_objects} \
        if bpy.data.collections.get("00_SITE_GRIDS_LEVELS") else set()
    hv = bpy.data.collections.get(S3.HVAC_ROOT)
    hvac_colls = [c.name for c in hv.children] if hv else []
    markers = marker_collections_all()
    occ = [site.code(i) for i in site.occ]
    hang = {code: S31.HANGER_COLL.format(code=code) for code in occ}
    pkc = sorted(c.name for c in bpy.data.collections if re.match(PACKER_RE, c.name))
    L3 = site.lv(2)
    files, report = [], []
    vs = S3.ViewState()
    for fname, ck, mode in list(S3.RENDER_JOBS) + list(S31.RENDER_JOBS31) + RENDER_JOBS32:
        if only and ck not in only and fname not in only:
            continue
        if ck not in cams:
            log(f"view {ck} has no camera - skipped")
            continue
        for c in S3.EXCLUDED_COLLS:
            vs.exclude(S3.COLL[c], True)
        for c in markers:
            vs.exclude(c, True)
        vs.exclude(S3.COLL["RESERVE"], mode not in ("floor", "plan"))
        if mode == "isolated":
            for ob in s1:
                if ob.name not in keep_iso:
                    vs.hide(ob)
            for c in hvac_colls:
                vs.exclude(c, True)
        if mode in ("floor", "interior", "plan"):
            top = L3["zn"] + 0.05 if mode == "interior" else L3["bs"] - 0.05
            for ob in s1:
                bb = S3.world_bbox(ob)
                if bb[2] > top or bb[5] < L3["z"] - 0.05:
                    vs.hide(ob)
            for code in occ:
                vs.exclude(f"HYD_{code}", code != L3["code"])
                vs.exclude(f"HVAC_{code}", code != L3["code"])
                vs.exclude(hang[code], code != L3["code"])
            for c in pkc:
                vs.exclude(c, c != PACKER_COLL.format(code=L3["code"]))
            for c in ("PLANT", "ROOF", "ROOF_SUP"):
                vs.exclude(S3.COLL[c], True)
            vs.exclude("HVAC_00_ROOF_PLANT", True)
            if mode != "interior":
                for c in ("RISER", "RISER_SUP"):
                    vs.exclude(S3.COLL[c], True)
                vs.exclude("HVAC_01_RISERS", True)
        bpy.context.view_layer.update()
        vis = [ob for ob in bpy.context.view_layer.objects if ob.type == "MESH" and not ob.hide_render
               and ob.visible_get()]
        n_mk = sum(1 for ob in vis if "HYD_marker" in ob.keys()
                   or ob.name.startswith(("HYD_ISSUE_", "HYD_S31_ISSUE_", "HYD_S32_ISSUE_")))
        n_h = sum(1 for ob in vis if ob.name.startswith("HYD_S31_BeamHanger_"))
        n_p = sum(1 for ob in vis if ob.name.startswith("HYD_S32_PackerSet_"))
        lv_p = sorted({ob.get("HYD_level") for ob in vis if ob.name.startswith("HYD_S32_PackerSet_")})
        report.append({"view": ck, "file": f"HBC_S32_{fname}.png", "mode": mode, "visible_mesh_objects": len(vis),
                       "visible_markers": n_mk, "visible_s31_hangers": n_h, "visible_s32_packer_sets": n_p,
                       "packer_levels_visible": lv_p})
        if not dry:
            sc.camera = cams[ck]
            path = os.path.join(out_dir, f"HBC_S32_{fname}.png")
            rs.filepath = path
            t0 = time.time()
            bpy.ops.render.render(write_still=True)
            files.append(path)
            log(f"render {fname} ({time.time() - t0:.1f} s)")
        else:
            log(f"dry run {ck}: {len(vis)} visible meshes, {n_mk} markers, {n_h} Stage 3.1 hangers, {n_p} Stage 3.2 "
                f"packer sets (levels {','.join(lv_p) or '-'})")
        vs.restore()
    (sc.camera, rs.resolution_x, rs.resolution_y, rs.resolution_percentage, rs.filepath,
     rs.image_settings.file_format, sc.eevee.taa_render_samples) = saved
    return files, report


def render_only32(a):
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    load_modules(a)
    if bpy.data.collections.get(COLL32["ROOT"]) is None:
        raise RuntimeError("no Stage 3.2 model found - open HORIZON_BC_STAGE_03_2.blend or pass --in")
    site = S3.Site()
    base = os.path.dirname(bpy.data.filepath) or os.getcwd()
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base, REPORT_DIR)
    files, rep = render_views32(site, collect_cams32(), os.path.join(rep_dir, "renders"), a["samples"], a["res"],
                                a["views"], dry=a["dry_run"])
    log(f"{len(files)} renders written to {os.path.join(rep_dir, 'renders')}" if not a["dry_run"]
        else f"dry run: {len(rep)} views checked, nothing rendered")
    return rep


# =============================================================================
# 8. REPORT TEXT
# =============================================================================
def fmt_xyz(p):
    return "(" + ", ".join(f"{c:.3f}" for c in p) + ")"


def report32(R, s31_report):
    L = []
    w = L.append
    bar = "=" * 100
    sub = "-" * 100
    run = R["run"]
    C = R["counters"]
    b0, a7 = R["lp_before"], R["lp_after"]
    w(bar)
    w(" HORIZON BUSINESS CENTER - STAGE 3.2 - SUPPORT GAP CORRECTIONS - VALIDATION REPORT")
    w(bar)
    w(" " + S3.DISCLAIMER)
    w(f" Script {run['script']} (uses {S31_SCRIPT} sha1 {run['stage3_1_script_sha1'][:12]}, {S3_SCRIPT} sha1 "
      f"{run['stage3_script_sha1'][:12]}) | Blender {run['blender']}")
    w(f" Input {run['input']} | run {run['seconds']} s | {run['date']} | final revision REV7")
    w(f" Previous Stage 3.2 run rolled back: {run['rolled_back_previous_stage3_2']} | baseline digest "
      f"{R['integrity']['baseline_digest'][:16]}")
    w("")
    w("1. SUMMARY")
    w(f"   Option A of S31-OBS-001 (chosen by the client): packers / cradles as new elements; no existing element, no "
      f"structure and no earlier stage changed.")
    w(f"   Rule H10 'support load path' (= the Stage 3.1 check, thresholds unchanged) at REV6: {b0['pairs']} "
      f"support-pipe contacts, {b0['pairs_gap_gt_1mm']} air gaps > 1 mm (max {b0['max_gap_mm']} mm) - S31-OBS-001 "
      f"reproduced exactly: {R['reproduced']}.")
    w(f"   Corrections: {R['n_sets']} packer sets (one per support) with {R['n_packers']} galvanised steel packers "
      f"({R['kinds'].get('cradle', 0)} cradles, {R['kinds'].get('flat', 0)} flat packers), "
      f"{R['steel_kg']:.1f} kg steel.")
    w(f"   REV7 rule H10 on the saved meshes: {a7['pairs']} contacts, {a7['pairs_gap_gt_1mm']} gaps > 1 mm (max "
      f"{a7['max_gap_mm']} mm). Gap findings resolved {C['h10_resolved']} of {C['h10_findings_rev6']}, unresolved "
      f"{C['h10_unresolved']}.")
    w(f"   Contacts on the saved meshes: {R['contacts']['summary']}.")
    w(f"   Clashes: {R['clash']['summary']}.")
    w(f"   Findings register REV0-REV7: {C['findings_total']} findings -> resolved {C['resolved']} (of which "
      f"{C['resolved_pending_approval']} pending structural approval of proposed openings), unresolved "
      f"{C['unresolved']}.")
    w(f"   Open approvals (unchanged): {C['proposed_openings']} proposed openings - {S31.STATUS_OPENINGS} "
      f"({S31.STATUS_OPENINGS_UK}), approved {C['proposed_openings_approved']}; {C['anchors_to_confirm']} M10 anchors of "
      f"the Stage 3.1 hangers - {STATUS_ANCHORS}.")
    for o in (R["obs_dup"], R["obs_int"]):
        if o["status"] == "OPEN":
            w(f"   New observation {o['id']} ({o['status']}): {o['summary']}")
    w(f"   Earlier stages intact: {R['integrity']['intact']} ({R['integrity']['objects_checked']} objects, "
      f"{R['integrity']['texts_checked']} text blocks, {R['integrity']['materials_checked']} materials checked).")
    w("")
    w("2. PRECONDITION - REPRODUCTION OF THE STAGE 3.1 CHECK (nothing is added without it)")
    w(f"   S31.load_path_check (unmodified Stage 3.1 code) on the REV6 meshes: {b0['summary']}")
    w(f"   Stage 3.1 record S31-OBS-001: {R['obs31_summary']}")
    w(f"   identical (pairs, gaps, max gap, per-support register of {len(b0['support_register'])} supports): "
      f"{R['reproduced']}")
    w(f"   per-pair mirror of the same algorithm (gives the pipe, support and position of every gap): aggregate equal "
      f"to the official result: {R['mirror_before_ok']}")
    w("")
    w("3. CRITERIA (never relaxed)")
    w(f"   H1-H9: unchanged (Stage 3 / 3.1 reports, appendix A). H10 adopted from S31-OBS-001: {H10['criterion']}.")
    w(f"   Packer acceptance (all must hold, otherwise the gap stays UNRESOLVED):")
    w(f"      - bottom face bears on a horizontal top face of the support (channel, arm, saddle) at 9 / 9 probes, top "
      f"face on the insulation polygon of the carried pipe (cradle) or")
    w(f"        on the saddle underside (flat packer) at 9 / 9 probes; contact tolerance {TOL * 1000:.1f} mm; probes "
      f"{EDGE * 1000:.1f} mm inside the footprint edges")
    w(f"      - insulation polygon taken from the carried pipe's own mesh (axis fitted on its end rings) must match the "
      f"scanned underside within {PROFILE_TOL * 1000:.2f} mm")
    w(f"      - no penetration deeper than {INSET * 1000:.1f} mm into anything: Stage 1 structure (evaluated, incl. "
      f"proposed openings), active ductwork, every active hydronic element incl. the carried")
    w(f"        pipe and its own support, Stage 3.1 hangers, reserved zones, other packers; an interior point (centre "
      f"column, mid height) not inside any solid")
    w(f"      - >= {CLEARANCE * 1000:.0f} mm soft clearance (Stage 3 H3 convention: a support is not a clash with the runs "
      f"it carries, support vs support is reported separately)")
    w(f"      - packer sizes tried longest / widest first: half length {', '.join(f'{x * 1000:.0f}' for x in PK_TL)} mm, "
      f"half width {', '.join(f'{x:.2f}' for x in PK_WN)} x insulation radius")
    w("")
    w("4. PACKER TYPES AND DESIGN")
    for k, v in R["design_rows"].items():
        w(f"   {k:<64} {v}")
    w(f"   gap filled (centre height) mm: {json.dumps(R['height_classes'])}")
    w(f"   by level: {json.dumps(R['by_level'])}")
    w(f"   by support type: {json.dumps(R['by_support_type'])}")
    w(f"   design: {R['design_seconds']} s; findings without a feasible packer: {R['design_failures']}")
    w("")
    w("5. REV7 VALIDATION ON THE CREATED BLENDER MESHES")
    w(f"   H10, Stage 3.1 algorithm (S31.load_path_check) with every support evaluated together with its packers: "
      f"{a7['summary']}")
    w(f"      per-pair mirror equal to the official result: {R['mirror7_ok']}; residual air <= 1 mm at "
      f"{R['residual']['pairs']} contacts, max {R['residual']['max_mm']} mm - {R['residual']['explanation']}")
    w(f"      The packers touch their neighbours with coincident faces. The Stage 3.1 ray scan keeps one inside / "
      f"outside flag and was written for single support meshes; to evaluate")
    w(f"      adjacent solids it is used in its interval form (each solid's vertical extent, solids closer than "
      f"{IV_EPS * 1e6:.0f} um adjacent). Equivalence on all REV6 pairs: {R['equivalence']}")
    w(f"   Cross-check with the unmodified Stage 3.1 ray scan (S31._air_to_steel) - packers represented "
      f"{SEP * 1e6:.0f} um clear of their contact faces in the check only: {R['cross_check']['summary']}")
    w(f"      both methods agree pair by pair: {R['cross_check']['agree']}")
    w(f"   Contacts: {R['contacts']['summary']}")
    mc = R["clash"]["min_clearance_to_non_exempt_m"]
    w(f"   Clashes: {R['clash']['summary']}; minimum clearance to non-exempt elements: "
      + ", ".join(f"{k} {v * 1000:.1f} mm" if v is not None else f"{k} none within {CLEARANCE * 1000:.0f} mm"
                  for k, v in mc.items()))
    for d in R["clash"]["detail"][:20]:
        w(f"      {d}")
    so = R["support_overlap"]
    w(f"   Support vs support (all {so['supports']} active supports, incl. clevis / riser clamps and Stage 3.1 hangers): "
      f"{so['pairs']} intersecting pairs")
    for p in so["detail"]:
        w(f"      {p['a']} x {p['b']} ({p['type_a']}): centres {p['centre_distance_m']} m apart, along {p['along_m']} m, "
          f"duplicate {p['duplicate']}")
    ld = R["loads"]
    w(f"   Load transfer (unfactored dead load: pipe + water + insulation over the H7 span criterion, conservative):")
    w(f"      max load per packer {ld['max_load_kN']} kN ({ld['max_load_at']})")
    w(f"      bearing on the insulation (cradles): max {ld['max_insulation_kPa']} kPa at {ld['max_insulation_at']}; "
      f"assumption: load-bearing insulation insert at every support, allowable {INSERT_BEARING_KPA:.0f} kPa -> "
      f"{ld['insulation_over_allowable']} over")
    w(f"      steel bearing (flat packers / cradle bases): max {ld['max_steel_MPa']} MPa (S235 fy {STEEL_FY_MPA:.0f} MPa)")
    w(f"      added dead load per support: max {ld['max_added_kg']} kg ({ld['max_added_at']}), total "
      f"{ld['total_added_kg']} kg")
    w("")
    w("6. VALIDATION ROUNDS (Stage 3.2)")
    w("   round  revision  scope                                              elements  findings  H1-H9  H10")
    for r in R["rounds32"]:
        br = r["findings_by_rule"]
        w(f"   {r['round']:>5}  {r['revision']:>8}  {r['scope'][:50]:<50} {r['elements']:>8}  {r['findings_total']:>8}  "
          f"{sum(v for k, v in br.items() if k != 'H10'):>5}  {br.get('H10', 0):>4}")
    w("   H1-H9 at REV7: not re-executed - their inputs (pipe network, all 16100 element records, all Stage 1-3.1 "
      "objects) are proven unchanged (section 11);")
    w("   the new packers are covered by the Stage 3.2 object-level checks above (H3 hard / containment / soft "
      "convention, H10).")
    w("")
    w("7. FINDINGS REGISTER REV0-REV7")
    w(f"   REV0-REV6 (Stage 3 / 3.1): {C['findings_total_stage3_1']} findings, unchanged")
    w(f"   rule H10 at REV6 (Stage 3.2): {C['h10_findings_rev6']} findings in {C['h10_issues']} issues (level x wing) -> "
      f"resolved {C['h10_resolved']}, unresolved {C['h10_unresolved']}")
    w(f"   total {C['findings_total']}: {json.dumps(C['status_counts'])}; final revision REV7: {C['findings_final']} "
      f"open findings")
    w("")
    w("8. UNRESOLVED ISSUES AND OBSERVATIONS")
    if R["unresolved_rows"]:
        for u in R["unresolved_rows"][:60]:
            w(f"   {u['id']} {u['level']} pipe {u['pipe']} on {u['support']}: gap {u['gap_mm']} mm; reason {u['reason']}")
    else:
        w("   none - every H10 gap is closed; no finding of REV0-REV7 remains open.")
    for od in (R["obs_dup"], R["obs_int"]):
        if od["status"] != "OPEN":
            continue
        w(f"   {od['id']} {od['status']} - {od['category']}")
        w(f"      {od['summary']}")
        for g in od.get("groups", []):
            w(f"      - {g['pairs']} x {g['category']}: {g['description']}")
            w(f"        e.g. {'; '.join(g['examples'])}")
            w(f"        proposal: {g['proposal']}")
        w(f"      handling: {od['handling']}")
        if not od.get("groups"):
            w(f"      proposal: {od['proposal']}")
        w(f"      effect: {od['effect']}")
    w(f"   S31-OBS-001: {R['obs31_status']}")
    w("")
    w("9. OPEN APPROVALS (status kept, not approved by Stage 3.2)")
    w(f"   Proposed openings (Stage 3): {C['proposed_openings']} - {S31.STATUS_OPENINGS} ({S31.STATUS_OPENINGS_UK}); "
      f"approved {C['proposed_openings_approved']}; the {C['resolved_pending_approval']} findings they resolve stay")
    w("   RESOLVED_PENDING_STRUCTURAL_APPROVAL; if an opening is rejected those findings re-open.")
    w(f"   Fixings (Stage 3.1): {C['anchors_to_confirm']} post-installed M10 anchors of the 24 beam-mounted hanger sets - "
      f"{STATUS_ANCHORS} ({STATUS_ANCHORS_UK}).")
    w("   Stage 3.2 packers are loose / clamped steel parts on existing supports: no fixing to the structure, no "
      "approval item added.")
    w("")
    w("10. QUANTITIES (REV7) AND CHANGE AGAINST REV6")
    for k, v in R["qdelta"].items():
        if v["delta"]:
            w(f"   {k:<30} REV6 {v['REV6']!s:>10}   REV7 {v['REV7']!s:>10}   delta {v['delta']:+}")
    pq = R["pq"]
    w(f"   packer sets {pq['packer_sets']}, packers {pq['packers']} (cradles {pq['by_kind'].get('cradle', 0)}, flat "
      f"{pq['by_kind'].get('flat', 0)}), steel {pq['steel_kg']} kg, contact area {pq['bearing_area_m2']} m2")
    w("   Unchanged: pipework, fittings, valves, fan coil units, plant, supports, hanger rods, insulation, loads, "
      "hydraulics.")
    w("")
    w("11. MODEL INTEGRITY (all earlier stages, incl. Stage 3 and 3.1)")
    it = R["integrity"]
    w(f"   intact: {it['intact']} | objects checked {it['objects_checked']} | modified {len(it['objects_modified'])} | "
      f"missing {len(it['objects_missing'])} | text blocks changed {len(it['texts_changed'])} | materials changed "
      f"{len(it['materials_changed'])} | materials added {len(it['materials_added'])} | collections changed "
      f"{len(it['collections_changed'])}")
    w(f"   world / render settings changed: {it['world_changed']} / {it['render_settings_changed']}; scene camera "
      f"{it['scene_camera']['after']} (unchanged); duplicate names {len(it['duplicate_names'])}")
    w(f"   element records REV6 unchanged apart from the added key 's32': {it['records_unchanged']}; Stage 3.1 "
      f"findings / issues / actions unchanged: {it['register_unchanged']}")
    w(f"   by request: view-layer exclusion of {len(it['visibility_changes_by_request'])} marker collections changed; "
      f"scene HBC_Stage {it['scene_stage']['before']} -> {it['scene_stage']['after']}")
    w(f"   Stage 3.2 adds {it['stage3_2_objects']} objects ({R['n_sets']} packer sets, {sum(R['markers'].values())} "
      f"markers, {it['stage3_2_cameras']} camera) and {len(TXT32)} text blocks; no material added.")
    w(f"   Re-run: a previous Stage 3.2 run is rolled back first; the baseline digest after the rollback must equal "
      f"the first run's ({it['baseline_digest'][:16]}).")
    w("")
    w("12. ISSUE MARKERS AND DEFAULT VISIBILITY (clean renders)")
    w(f"   Stage 3.2 markers (one outline per support): {COLL32['OPEN']} (red, REV6 gaps) {R['markers']['open']} "
      f"objects; {COLL32['RESOLVED']} (green) {R['markers']['resolved']}; {COLL32['UNRESOLVED']} (red) "
      f"{R['markers']['unresolved']}")
    w("   Every marker collection of every stage is kept and excluded from the view layer by default:")
    for k, v in R["visibility"].items():
        w(f"      {k:<36} excluded: {v['before']} -> {v['after']}")
    w("")
    w("13. VIEWS AND LOCAL RENDERS (not rendered in this run)")
    for v in R["views"]:
        w(f"   {v['camera']:<52} view '{v['view']}' ({v['mode']}) -> {v['file']}")
    w("   Render locally without rebuilding (all issue markers hidden, single-floor views isolate L03 incl. its "
      "hangers and packers):")
    w(f"     blender -b {DEFAULT_OUT} -P horizon_bc_stage3_2_support_gap_corrections.py -- --render-only")
    w("     optional: --samples 128 --res 3840x2160 --views floor_L03,s32_packer_L03   (--dry-run lists visibility only)")
    w("")
    w("14. ASSUMPTIONS AND LIMITATIONS")
    w("   - Demonstration model generated by an AI-assisted script; packers are schematic galvanised steel parts "
      "(LOD 300-350), shown as one solid each.")
    w("   - Cradles follow the 16-sided insulation polygon of the model; a real pipe shoe / cradle follows the round "
      "insulation (or a load-bearing insert) - same contact line.")
    w(f"   - ASSUMPTION: load-bearing insulation inserts (e.g. high-density PUR / PIR blocks with vapour barrier for "
      f"CHW) at every support; allowable bearing {INSERT_BEARING_KPA:.0f} kPa to be confirmed")
    w("     with the insulation / support manufacturer. Loads are unfactored dead loads over the H7 span criterion "
      "(upper bound of the tributary length); no seismic,")
    w("     thermal-movement, guide / anchor or dynamic loads; packer fixing (tack weld / clip to the saddle or "
      "channel) to be detailed in the support submittal.")
    w("   - Contact is geometric (coincident faces within 0.2 mm on the model); manufacturing tolerances and shims "
      "are for site.")
    w(f"   - {R['obs_dup']['id']} / {R['obs_int']['id']}: duplicate and intersecting Stage 3 supports are kept as "
      "they are (Stage 3 element changes need approval); one shared cradle bears on both duplicates.")
    w("   - Plumbing, fire protection and electrical systems are NOT modelled (reserved zones only) - next stages.")
    w(bar)
    w("")
    w("APPENDIX A - STAGE 3.1 VALIDATION REPORT (historical, REV0-REV6, unchanged)")
    w(sub)
    return "\n".join(L) + "\n" + s31_report


# =============================================================================
# 9. ARGUMENTS AND MAIN
# =============================================================================
def parse_args(argv):
    a = {"in": None, "out": None, "reports": None, "s3": None, "s31": None, "render_only": False, "samples": None,
         "res": None, "views": None, "dry_run": False}
    if argv is None:
        argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    i = 0
    while i < len(argv):
        k = argv[i]
        if k in ("--in", "--out", "--reports", "--s3", "--s31", "--samples", "--res", "--views") and i + 1 < len(argv):
            v = argv[i + 1]
            if k == "--samples":
                v = int(v)
            elif k == "--res":
                v = tuple(int(x) for x in v.lower().split("x"))
            elif k == "--views":
                v = [x.strip() for x in v.split(",") if x.strip()]
            a[k[2:]] = v
            i += 2
            continue
        if k == "--render-only":
            a["render_only"] = True
        elif k == "--dry-run":
            a["dry_run"] = True
        elif k == "--no-render":
            pass                        # accepted for symmetry: this script never renders while building
        i += 1
    return a


def main(argv=None):
    t_start = time.time()
    a = parse_args(argv)
    if a["render_only"]:
        return render_only32(a)
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    p31, sha31, s3_path, s3_sha = load_modules(a)
    sc = bpy.context.scene
    T31 = S31.TXT31
    rolled = rollback32()
    bpy.context.view_layer.update()
    stage_now = sc.get("HBC_Stage")
    if any(t not in bpy.data.texts for t in T31.values()) or bpy.data.collections.get(S31.COLL31["ROOT"]) is None \
            or not is31(stage_now):
        raise RuntimeError(f"Stage 3.1 model not found (scene HBC_Stage = {stage_now}): open HORIZON_BC_STAGE_03_1.blend "
                           "(or a Stage 3.2 file) or pass --in")
    for k in ("OPEN", "RESOLVED", "UNRESOLVED", "VIEW", "ROOT"):
        if bpy.data.collections.get(COLL32[k]) is not None:
            raise RuntimeError(f"collection {COLL32[k]} exists outside a Stage 3.2 run")
    log(f"Stage 3.2 start ({'previous Stage 3.2 run rolled back' if rolled else 'fresh'}); Blender "
        f"{bpy.app.version_string}; Stage 3.1 script {p31}; Stage 3 script {s3_path}")
    before = snapshot32()
    baseline = S31.snapshot_digest(before)
    log(f"baseline snapshot: {before['counts']} ({before['seconds']} s), digest {baseline[:16]}")
    meta31 = json.loads(bpy.data.texts[T31["elements"]].as_string(), object_pairs_hook=OrderedDict)
    J31 = json.loads(bpy.data.texts[T31["corrections"]].as_string(), object_pairs_hook=OrderedDict)
    Q31 = json.loads(bpy.data.texts[T31["quantities"]].as_string(), object_pairs_hook=OrderedDict)
    s31_report = bpy.data.texts[T31["report"]].as_string()
    rec_digest0 = records_digest(meta31["elements"])
    reg_digest0 = hashlib.sha1(json.dumps([J31["findings"], J31["issues"], J31["actions"]]).encode()).hexdigest()
    M = S31.material_lookup()
    galv = bpy.data.materials.get("HYD_Support_Galvanised")
    if galv is None:
        raise RuntimeError("material HYD_Support_Galvanised not found")
    site = S3.Site()

    # ------------------------------------------------------------------ REV6: H10 (Stage 3.1 check) reproduced
    lp0 = S31.load_path_check(meta31)
    obs31 = next(o for o in J31["observations"] if o["id"] == "S31-OBS-001")
    reproduced = all(lp0[k] == obs31[k] for k in ("pairs", "pairs_in_contact", "pairs_gap_gt_1mm", "max_gap_mm",
                                                  "supports_checked", "pipes_checked")) and \
        dict(lp0["support_register"]) == dict(obs31["support_register"])
    log(f"REV6 H10 (S31.load_path_check): {lp0['summary']} - reproduces S31-OBS-001: {reproduced}")
    if not reproduced:
        raise RuntimeError("the Stage 3.1 load-path check does not reproduce S31-OBS-001 - nothing changed")
    sups, typ_skip = support_list(meta31)
    sup_by_id = {s["e"]["id"]: s for s in sups}
    comps0 = {}

    def comps_of(i):
        if i not in comps0:
            comps0[i] = components(sups[i]["ob"])
        return comps0[i]
    t1 = time.time()
    pairs = lp_scan(meta31, sups, OrderedDict([
        ("s31", lambda i, x, y, zb: ORIG_AIR(sups[i]["bvh"], sups[i]["mats"], x, y, zb)),
        ("iv", lambda i, x, y, zb: air_iv(comps_of(i), x, y, zb, S31.LP_REACH))]))
    agg_s31, agg_iv = lp_aggregate(pairs, "s31"), lp_aggregate(pairs, "iv")
    mirror_ok = lp_matches(lp0, agg_s31)
    n_diff = sum(1 for x in pairs if x["gaps"]["s31"] != x["gaps"]["iv"])
    equivalence = (f"{len(pairs)} pairs, per-pair differences between the ray scan and its interval form: {n_diff}; "
                   f"aggregate equal: {lp_matches(lp0, agg_iv)}")
    log(f"per-pair mirror: {len(pairs)} pairs ({time.time() - t1:.1f} s); equal to the official result: {mirror_ok}; "
        f"{equivalence}")
    if not mirror_ok or n_diff:
        raise RuntimeError("per-pair mirror / interval scan differ from the Stage 3.1 check - nothing changed")
    gaps = [x for x in pairs if x["gaps"]["s31"] is not None and x["gaps"]["s31"] > S31.LP_GAP]
    for x in gaps:
        x["gap"] = x["gaps"]["s31"]
        x["zb0"] = x["best"]["s31"][2]
        x["off"] = x["best"]["s31"][1]
        x["level"] = x["se"].get("level") or "RF"
        x["wing"] = x["se"].get("wing") or "-"
    gaps.sort(key=lambda x: (S3.lvl_rank(x["level"]), {"W": 0, "E": 1}.get(x["wing"], 2), x["se"]["draw_order"],
                             x["e"]["id"]))

    # ------------------------------------------------------------------ support vs support, obstacles, design
    so_items, so_pairs = support_overlaps(meta31)
    overlap_of = defaultdict(set)
    for p in so_pairs:
        overlap_of[p["a"]].add(p["b"])
        overlap_of[p["b"]].add(p["a"])
    log(f"support vs support: {len(so_items)} supports, {len(so_pairs)} intersecting pairs "
        f"({sum(1 for p in so_pairs if p['duplicate'])} duplicates)")
    obs = S3.Obstacles()
    n1, nh = obs.build()
    hyd = HydIndex(hydronic_objects())
    log(f"obstacles: {n1} Stage 1 objects, {nh} active HVAC objects, {len(hyd.objs)} hydronic objects")
    t1 = time.time()
    D = Designer(sups, obs, hyd, overlap_of)
    D.gap_by = {(x["e"]["id"], sups[x["i"]]["e"]["id"]): x for x in gaps}
    unres = []
    for x in gaps:
        res, why = D.design(x)
        x["design"] = res
        x["why"] = why
        if res is None:
            unres.append(x)
    design_s = round(time.time() - t1, 1)
    placed = D.placed
    log(f"design: {len(placed)} packers for {len(gaps) - len(unres)} of {len(gaps)} gaps ({design_s} s); without a "
        f"feasible packer: {len(unres)}")

    # ------------------------------------------------------------------ IDs, objects, records
    total31 = len(meta31["elements"])
    nxt = max(int(e["id"][-5:]) for e in meta31["elements"])
    by_sup = defaultdict(list)
    for pk in placed:
        by_sup[pk["sid"]].append(pk["uid"])
    set_sids = sorted(by_sup, key=lambda sid: (sup_by_id[sid]["e"]["draw_order"], sid))
    levels = sorted({sup_by_id[sid]["e"].get("level") or "RF" for sid in set_sids}, key=S3.lvl_rank)
    C = build_collections32(levels)
    sets, recs = [], []
    nsets = len(set_sids)
    for j, sid in enumerate(set_sids, 1):
        se = sup_by_id[sid]["e"]
        lvl = se.get("level") or "RF"
        eid = f"{se['system']}-{se['wing']}-{S3.id_level(lvl)}-{nxt + j:05d}"
        geo = S3.Geo()
        uids = sorted(by_sup[sid], key=lambda u: (placed[u]["pipe"], placed[u]["ll"]))
        for k, u in enumerate(uids, 1):
            pk = placed[u]
            v0, f0 = len(geo.v), len(geo.f)
            vol, hmax = packer_geo(geo, pk)
            pk.update(id=f"{eid}/P{k:02d}", set_id=eid, vrange=(v0, len(geo.v)), frange=(f0, len(geo.f)),
                      volume=vol, h_max=hmax)
        name = f"HYD_S32_PackerSet_{eid}"
        bb = S3.bbox_of(geo.v)
        draw = total31 + j
        key = f"{se['key']}|PK"
        ob = make_object32(name, geo, [galv], C[("PK", lvl)])
        for pk in (placed[u] for u in uids):
            pk["object"] = ob.name
        nk = Counter(placed[u]["kind"] for u in uids)
        props = OrderedDict((("HYD_id", eid), ("HYD_key", key), ("HYD_class", "Support Packer Set"),
                             ("HYD_type", PACKER_TYPE), ("HYD_system", se["system"]), ("HYD_level", lvl),
                             ("HYD_wing", se["wing"]), ("HYD_network", se["network"]), ("HYD_size", PACKER_SIZE),
                             ("HYD_rev", "REV7"), ("HYD_change", "added"), ("HYD_draw_order", draw), ("HYD_draw_t", 1.0),
                             ("HYD_s32_step", j), ("HYD_cad_layer", se["cad_layer"]), ("BIM_Category", "Support Packer Set"),
                             ("HYD_parent_support", sid), ("HYD_packers", len(uids)), ("HYD_cradles", nk.get("cradle", 0)),
                             ("HYD_flat_packers", nk.get("flat", 0))))
        for k, v in props.items():
            ob[k] = v
        path = [S3.rnd(Vector(se["path"][0])), S3.rnd(Vector(se["path"][-1]))] if se.get("path") else None
        ob["HYD_Path"] = json.dumps(path)
        rec = OrderedDict(
            id=eid, draw_order=draw, **{"class": "Support Packer Set"}, type=PACKER_TYPE, plan_symbol="PACKER",
            system=se["system"], system_name=se["system_name"], family=None, level=lvl, wing=se["wing"],
            network=se["network"], size=PACKER_SIZE, dn=None, flow_ls=0.0, length_m=0.0, velocity_ms=None,
            dp_Pa_m=None, insulation_mm=None, parent=sid, path=path, plan_path=se.get("plan_path"),
            z_range=[round(bb[2], 4), round(bb[5], 4)], rev="REV7", change="added", rev0_draw_order=None,
            supersedes=None, issues=[], object=ob.name, cad_layer=se["cad_layer"], bbox=S3.rnd(bb, 4), draw_t=1.0,
            phase=32, key=key, data=OrderedDict(), stage=3.2, s32_step=j, s32_t=round(j / max(1, nsets), 5))
        st = {"id": eid, "support": sid, "support_type": se["type"], "level": lvl, "wing": se["wing"], "uids": uids,
              "object": ob.name, "rec": rec, "draw": draw, "key": key, "bb": bb, "step": j}
        sets.append(st)
        recs.append(rec)
    set_of_sid = {st["support"]: st for st in sets}
    for pk in placed:
        pk["shared_sup_objs"] = [sup_by_id[s2]["ob"].name for s2 in pk["shared_by"]]
    log(f"objects: {len(sets)} packer sets ({recs[0]['id'] if recs else '-'} .. {recs[-1]['id'] if recs else '-'}), "
        f"{len(placed)} packers")

    # ------------------------------------------------------------------ REV7 checks on the saved meshes
    pk_comps = defaultdict(list)                     # support index -> packer solids bearing on / carried by it
    sep_tri = {}
    sidx = {s["e"]["id"]: i for i, s in enumerate(sups)}
    for pk in placed:
        ob = bpy.data.objects[pk["object"]]
        cs = components(ob, mat_override=1, vranges=[pk["vrange"]])
        for sid2 in [pk["sid"]] + pk["shared_by"]:
            pk_comps[sidx[sid2]].append((pk, cs))
    comps7 = {}

    def comps7_of(i):
        if i not in comps7:
            comps7[i] = comps_of(i) + [c for pk, cs in pk_comps.get(i, []) for c in cs]
        return comps7[i]

    def sep_of(i):
        """Support mesh + its packers, packers SEP clear of their contact faces (vertical), for the unmodified
        Stage 3.1 ray scan only."""
        if i in sep_tri:
            return sep_tri[i]
        s = sups[i]
        if i not in pk_comps:
            sep_tri[i] = (s["bvh"], s["mats"])
            return sep_tri[i]
        ob = s["ob"]
        me = ob.data
        me.calc_loop_triangles()
        mw = ob.matrix_world
        V = [mw @ v.co for v in me.vertices]
        T = [tuple(t.vertices) for t in me.loop_triangles]
        Mt = [t.material_index for t in me.loop_triangles]
        for pk, cs in pk_comps[i]:
            pob = bpy.data.objects[pk["object"]]
            PV, polys = packer_mesh(pob, pk)
            zlo = min(v.z for v in PV)
            n0 = len(V)
            V += [Vector((v.x, v.y, v.z + SEP if abs(v.z - zlo) < 1e-7 else v.z - SEP)) for v in PV]
            for p in polys:
                for k in range(1, len(p) - 1):
                    T.append((n0 + p[0], n0 + p[k], n0 + p[k + 1]))
                    Mt.append(1)
        sep_tri[i] = (BVHTree.FromPolygons(V, T), Mt)
        return sep_tri[i]

    # official Stage 3.1 check, every support evaluated together with its packers (interval form)
    cs_cache = {}
    sup_obj_idx = {s["ob"].name: i for i, s in enumerate(sups)}

    def tri_patched(ob):
        r = ORIG_TRI(ob)
        i = sup_obj_idx.get(ob.name)
        if r is None or i is None:
            return r
        if i not in cs_cache:
            cs_cache[i] = CompSet(comps7_of(i), r[0])
        return (cs_cache[i],) + tuple(r[1:])

    def air_patched(bvh, mats, x, y, z0):
        if isinstance(bvh, CompSet):
            return air_iv(bvh.comps, x, y, z0, S31.LP_REACH)
        return ORIG_AIR(bvh, mats, x, y, z0)
    S31._tri_bvh, S31._air_to_steel = tri_patched, air_patched
    try:
        lp7 = S31.load_path_check(meta31)
    finally:
        S31._tri_bvh, S31._air_to_steel = ORIG_TRI, ORIG_AIR
    log(f"REV7 H10 (S31.load_path_check, supports with packers): {lp7['summary']}")
    t1 = time.time()
    pairs7 = lp_scan(meta31, sups, OrderedDict([
        ("iv", lambda i, x, y, zb: air_iv(comps7_of(i), x, y, zb, S31.LP_REACH)),
        ("s31_sep", lambda i, x, y, zb: ORIG_AIR(*sep_of(i), x, y, zb))]))
    agg7, aggsep = lp_aggregate(pairs7, "iv"), lp_aggregate(pairs7, "s31_sep")
    mirror7_ok = lp_matches(lp7, agg7)
    agree = sum(1 for x in pairs7 if (x["gaps"]["iv"] is not None and x["gaps"]["iv"] > S31.LP_GAP) !=
                (x["gaps"]["s31_sep"] is not None and x["gaps"]["s31_sep"] > S31.LP_GAP))
    cross = {"summary": f"{aggsep['pairs']} contacts, {aggsep['pairs_gap_gt_1mm']} gaps > 1 mm (max "
                        f"{aggsep['max_gap_mm']} mm); residual air <= 1 mm at {aggsep['pairs_with_residual_air_le_1mm']}"
                        f" contacts, max {aggsep['max_residual_air_mm']} mm",
             "agree": agree == 0, "disagreeing_pairs": agree,
             "pairs": aggsep["pairs"], "gaps_gt_1mm": aggsep["pairs_gap_gt_1mm"], "max_gap_mm": aggsep["max_gap_mm"],
             "pairs_with_residual_air_le_1mm": aggsep["pairs_with_residual_air_le_1mm"],
             "max_residual_air_mm": aggsep["max_residual_air_mm"]}
    residual = OrderedDict(pairs=agg7["pairs_with_residual_air_le_1mm"], max_mm=agg7["max_residual_air_mm"],
                           explanation=f"air layers thinner than {PK_MIN_H * 1000:.1f} mm (= the contact tolerance "
                                       f"{TOL * 1000:.1f} mm) are treated as contact and not filled - typically the "
                                       f"Stage 3 saddle sitting up to 0.1 mm below the insulation of a smaller pipe; "
                                       f"rule H10 limit {S31.LP_GAP * 1000:.0f} mm unchanged")
    log(f"REV7 per-pair mirror ({time.time() - t1:.1f} s): equal to the official result {mirror7_ok}; residual air "
        f"<= 1 mm at {residual['pairs']} contacts, max {residual['max_mm']} mm; unmodified Stage 3.1 ray scan: "
        f"{cross['summary']}; disagreeing pairs {agree}")
    if not mirror7_ok:
        raise RuntimeError("REV7 per-pair mirror differs from S31.load_path_check - result not trusted")
    after_of = {(x["e"]["id"], x["se"]["id"]): x for x in pairs7}

    pipe_bvh_cache = {}

    def pipe_bvh(name):
        if name not in pipe_bvh_cache:
            pipe_bvh_cache[name] = ORIG_TRI(bpy.data.objects[name])[0]
        return pipe_bvh_cache[name]
    contacts = check_contacts(placed, sup_by_id, pipe_bvh)
    log(f"contacts: {contacts['summary']}")
    rec_by_obj = {e["object"]: e for e in meta31["elements"] if e.get("object")}
    runs_of_support = defaultdict(set)
    for x in pairs:
        r = S3.run_of(x["e"]["key"])
        if r:
            runs_of_support[x["se"]["id"]].add(r)
    clash = check_clashes(placed, obs, hyd, rec_by_obj, runs_of_support)
    log(f"clashes: {clash['summary']} ({clash['seconds']} s)")

    # loads
    max_load, max_ins, max_st, added = (0, None), (0, None), (0, None), defaultdict(float)
    over = 0
    for pk in placed:
        fam = S3.fam_of(pk["sysc"])
        kgm = S31.pipe_kg_m(fam, pk["dn"])
        L = S3.support_spacing(pk["dn"])
        F = kgm * 9.81 * L
        A = (pk["t1"] - pk["t0"]) * 2 * pk["wn"]
        sig = F / A
        pk["load"] = OrderedDict(pipe_kg_m=round(kgm, 2), tributary_m=L, load_kN=round(F / 1000, 4),
                                 bearing_area_m2=round(A, 6), bearing_kPa=round(sig / 1000, 1),
                                 mass_kg=round(pk["volume"] * STEEL_RHO, 3))
        if F > max_load[0]:
            max_load = (F, pk["id"])
        if pk["kind"] == "cradle":
            if sig > max_ins[0]:
                max_ins = (sig, pk["id"])
            if sig / 1000 > INSERT_BEARING_KPA:
                over += 1
        if sig > max_st[0]:
            max_st = (sig, pk["id"])
        added[pk["sid"]] += pk["volume"] * STEEL_RHO
    mxa = max(added.items(), key=lambda kv: (kv[1], kv[0])) if added else ("-", 0.0)
    loads = OrderedDict(max_load_kN=round(max_load[0] / 1000, 3), max_load_at=max_load[1],
                        max_insulation_kPa=round(max_ins[0] / 1000, 1), max_insulation_at=max_ins[1],
                        insulation_allowable_kPa_assumed=INSERT_BEARING_KPA, insulation_over_allowable=over,
                        max_steel_MPa=round(max_st[0] / 1e6, 3), max_steel_at=max_st[1], steel_fy_MPa=STEEL_FY_MPA,
                        max_added_kg=round(mxa[1], 2), max_added_at=mxa[0],
                        total_added_kg=round(sum(added.values()), 2),
                        method="unfactored dead load of the carried pipe (pipe + water + insulation, Stage 3.1 "
                               "pipe_kg_m) over the H7 span criterion (upper bound of the tributary length) on the "
                               "packer's plan bearing area")
    log(f"loads: max {loads['max_load_kN']} kN per packer, insulation bearing max {loads['max_insulation_kPa']} kPa "
        f"({over} over {INSERT_BEARING_KPA:.0f} kPa), steel {loads['max_steel_MPa']} MPa")

    # ------------------------------------------------------------------ findings, issues, actions, markers
    bad_pk = {f.split(":")[0] for f in contacts["failed"]} | set(clash["failed_packers"])
    bad_why = dict(clash["failed_reason"])
    for f in contacts["failed"]:
        bad_why.setdefault(f.split(":")[0], "contact: " + f)
    f32 = []
    issue_of = OrderedDict()
    for n, x in enumerate(gaps, 1):
        fid = f"S32-F-{n:05d}"
        ik = (x["level"], x["wing"])
        if ik not in issue_of:
            issue_of[ik] = {"id": f"S32-ISS-{len(issue_of) + 1:03d}", "findings": []}
        issue_of[ik]["findings"].append(fid)
        a7x = after_of.get((x["e"]["id"], x["se"]["id"]))
        g7 = a7x["gaps"]["iv"] if a7x else None
        gsep = a7x["gaps"]["s31_sep"] if a7x else None
        uids = [d["uid"] for d in (x["design"] or [])]
        ok = x["design"] is not None and g7 is not None and g7 <= S31.LP_GAP and gsep is not None and \
            gsep <= S31.LP_GAP and not any(placed[u]["id"] in bad_pk for u in uids)
        fail = []
        if not ok:
            if x["design"] is None:
                fail.append("no packer met every condition - " + json.dumps(x["why"] or {}))
            else:
                if g7 is None or g7 > S31.LP_GAP:
                    fail.append("REV7 air " + ("not measured" if g7 is None else f"{g7 * 1000:.1f} mm") + " (limit 1.0 mm)")
                if gsep is None or gsep > S31.LP_GAP:
                    fail.append("Stage 3.1 ray scan " + ("not measured" if gsep is None else f"{gsep * 1000:.1f} mm"))
                fail += [bad_why.get(placed[u]["id"], placed[u]["id"] + ": contact / clash check failed")
                         for u in uids if placed[u]["id"] in bad_pk]
        f32.append({"fid": fid, "x": x, "issue": issue_of[ik]["id"], "after": g7, "after_s31": gsep, "uids": uids,
                    "how": [d["how"] for d in (x["design"] or [])], "status": "RESOLVED" if ok else "UNRESOLVED",
                    "fail": fail})
    for x in f32:
        pkid = [placed[u]["id"] for u in x["uids"]]
        x["packers"] = pkid
        x["sets"] = sorted({placed[u]["set_id"] for u in x["uids"]})
    actions = []
    act_of_set = {}
    for st in sets:
        aid = f"S32-A{st['step']:04d}"
        act_of_set[st["id"]] = aid
    fids_of_set = defaultdict(list)
    for x in f32:
        if x["status"] == "RESOLVED":
            for s_ in x["sets"]:
                fids_of_set[s_].append(x["fid"])
    for st in sets:
        pks = [placed[u] for u in st["uids"]]
        nk = Counter(pk["kind"] for pk in pks)
        actions.append(OrderedDict(
            id=act_of_set[st["id"]], round=10, stage=3.2, detected_in="REV6", applied_in="REV7", kind="support_packers",
            title=f"Support packer set {st['id']} on {st['support']} ({st['level']} {st['wing']}, {st['support_type']}): "
                  f"{nk.get('cradle', 0)} cradle(s), {nk.get('flat', 0)} flat packer(s)",
            parameters=OrderedDict(packer_set=st["id"], support=st["support"], object=st["object"],
                                   packers=[pk["id"] for pk in pks],
                                   gaps_filled_mm=[round((pk["hh"] - pk["ll"]) * 1000, 2) for pk in pks],
                                   shared_with=sorted({s2 for pk in pks for s2 in pk["shared_by"]})),
            findings=fids_of_set.get(st["id"], []), requires_structural_approval=False,
            fixing_confirmation="packer tack-welded / clipped to the saddle or channel - detail in the support submittal"))
    issues32 = OrderedDict()
    for x in f32:
        issues32.setdefault(x["issue"], []).append(x)
    markers = {"open": 0, "resolved": 0, "unresolved": 0}
    marker_names = {}
    for iss, xs in issues32.items():
        f0 = xs[0]["x"]
        props = {"HYD_issue": iss, "HYD_rule": "H10", "HYD_level": f0["level"], "HYD_wing": f0["wing"],
                 "HYD_findings": f"{xs[0]['fid']}..{xs[-1]['fid']} ({len(xs)})"}

        def boxes(sel):
            seen = OrderedDict()
            for y in sel:
                seen.setdefault(y["x"]["se"]["id"], S3.rnd(y["x"]["se"]["bbox"]))
            return list(seen.values())
        nm = marker32(f"HYD_S32_ISSUE_{iss}_OPEN_REV6", boxes(xs), M["MK_OPEN"], C["OPEN"],
                      dict(props, HYD_marker="open_rev6_h10", HYD_status="OPEN", HYD_detected_in="REV6"))
        markers["open"] += 1
        res = [y for y in xs if y["status"] == "RESOLVED"]
        un = [y for y in xs if y["status"] != "RESOLVED"]
        nm_r = nm_u = None
        if res:
            nm_r = marker32(f"HYD_S32_ISSUE_{iss}_RESOLVED_REV7", boxes(res), M["MK_OK"], C["RESOLVED"],
                            dict(props, HYD_marker="resolved_rev7", HYD_status="RESOLVED"))
            markers["resolved"] += 1
        if un:
            nm_u = marker32(f"HYD_S32_ISSUE_{iss}_UNRESOLVED_REV7", boxes(un), M["MK_OPEN"], C["UNRESOLVED"],
                            dict(props, HYD_marker="unresolved_rev7", HYD_status="UNRESOLVED"))
            markers["unresolved"] += 1
        for y in xs:
            y["marker_open"] = nm
            y["marker_final"] = nm_r if y["status"] == "RESOLVED" else nm_u
        marker_names[iss] = {"open": nm, "resolved": nm_r, "unresolved": nm_u}
    f_of_sup = defaultdict(list)
    f_of_pipe = defaultdict(list)
    for x in f32:
        f_of_sup[x["x"]["se"]["id"]].append(x)
        f_of_pipe[x["x"]["e"]["id"]].append(x)
    for st in sets:
        xs = [y for y in f32 if st["id"] in y["sets"]]
        isss = sorted({y["issue"] for y in xs})
        ob = bpy.data.objects[st["object"]]
        ob["HYD_s32_resolves"] = ",".join(y["fid"] for y in xs)
        ob["HYD_issues"] = ",".join(isss)
        rec = st["rec"]
        rec["issues"] = isss
        pks = [placed[u] for u in st["uids"]]
        rec["data"] = OrderedDict(
            support=st["support"], support_type=st["support_type"], role="Stage 3.2 correction - packers filling the "
            "load-path gaps of the support (rule H10)", stage=3.2, packers=len(pks),
            cradles=sum(1 for p in pks if p["kind"] == "cradle"), flat_packers=sum(1 for p in pks if p["kind"] == "flat"),
            steel_kg=round(sum(p["volume"] for p in pks) * STEEL_RHO, 3), resolves_findings=[y["fid"] for y in xs],
            items=[OrderedDict(
                id=p["id"], kind=p["kind"], pipe=p["pipe"], pipe_key=p["pipe_key"], dn=p["dn"],
                above="insulation" if p["kind"] == "cradle" else "saddle",
                below="support steel" if p.get("below_mat", 0) == 0 else "saddle",
                z_bottom=round(p["ll"], 5), z_top_centre=round(p["hh"], 5), gap_filled_mm=round((p["hh"] - p["ll"]) * 1000, 2),
                max_height_mm=round(p["h_max"] * 1000, 2), length_mm=round((p["t1"] - p["t0"]) * 1000, 1),
                width_mm=round(2 * p["wn"] * 1000, 1), centre=S3.rnd(p["q"] + p["u"] * ((p["t0"] + p["t1"]) / 2), 4),
                axis=S3.rnd(p["u"], 5), contact=p.get("contact"), load=p.get("load"),
                shared_with=p["shared_by"]) for p in pks])
    # ------------------------------------------------------------------ detail camera, visibility
    cam, cam_info = detail_camera32(site, C, obs, hyd, placed, sets)
    log(f"detail camera: {cam.name if cam else cam_info.get('note')}")
    vis_prev = OrderedDict()
    vl = bpy.context.view_layer.layer_collection
    for name in marker_collections_all():
        if name in COLL32.values():
            continue
        lc = S3.find_lc(vl, name)
        vis_prev[name] = bool(lc.exclude) if lc else None
    for name in list(vis_prev) + [COLL32[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED")]:
        S3.set_exclude(name, True)
    sc["HBC_S32_prev_visibility"] = json.dumps(vis_prev)
    sc["HBC_S32_prev_stage"] = stage_now
    visibility = OrderedDict((k, {"before": v, "after": True}) for k, v in vis_prev.items())
    for k in ("OPEN", "RESOLVED", "UNRESOLVED"):
        visibility[COLL32[k]] = {"before": None, "after": True}

    # ------------------------------------------------------------------ quantities
    Q7 = OrderedDict(Q31)
    Q7["stage"] = 3.2
    Q7["title"] = "Heating and cooling (hydronic) quantities - Stage 3.2 (REV7)"
    steel_kg = round(sum(pk["volume"] for pk in placed) * STEEL_RHO, 2)
    kinds = Counter(pk["kind"] for pk in placed)
    hcls = Counter()
    for pk in placed:
        h = (pk["hh"] - pk["ll"]) * 1000
        lab = "<3" if h < 3 else "3-5" if h < 5 else "5-10" if h < 10 else "10-15" if h < 15 else "15-20" if h < 20 else ">=20"
        hcls[lab] += 1
    order_h = ["<3", "3-5", "5-10", "10-15", "15-20", ">=20"]
    by_level = OrderedDict((lv, sum(1 for pk in placed if (sup_by_id[pk["sid"]]["e"].get("level") or "RF") == lv))
                           for lv in levels)
    by_type = OrderedDict((t, sum(1 for pk in placed if sup_by_id[pk["sid"]]["e"]["type"] == t))
                          for t in sorted({sup_by_id[pk["sid"]]["e"]["type"] for pk in placed}))
    sizes = Counter((pk["kind"], round((pk["t1"] - pk["t0"]) * 1000)) for pk in placed)
    pq = OrderedDict(
        packer_sets=len(sets), packers=len(placed), by_kind=OrderedDict(sorted(kinds.items())),
        steel_kg=steel_kg, bearing_area_m2=round(sum((pk["t1"] - pk["t0"]) * 2 * pk["wn"] for pk in placed), 4),
        gap_filled_mm=OrderedDict((k, hcls.get(k, 0)) for k in order_h if hcls.get(k)),
        gap_filled_range_mm=[round(min((pk["hh"] - pk["ll"]) * 1000 for pk in placed), 2),
                             round(max((pk["hh"] - pk["ll"]) * 1000 for pk in placed), 2)] if placed else None,
        by_level=by_level, by_wing=OrderedDict((w_, sum(1 for pk in placed if sup_by_id[pk["sid"]]["e"]["wing"] == w_))
                                               for w_ in ("W", "E")),
        by_support_type=by_type,
        by_size=OrderedDict((f"{k} {l} mm long", v) for (k, l), v in sorted(sizes.items())),
        shared_cradles=sum(1 for pk in placed if pk["shared_by"]),
        note="packers are accessories of existing supports: the support count and hanger rods are unchanged")
    Q7["stage3_2_changes"] = pq
    summ = OrderedDict(Q31["summary"])
    if Q31["summary"].get("elements") != total31:
        raise RuntimeError("Stage 3.1 quantities: element count does not match the element records")
    summ["elements"] = total31 + len(recs)               # element records incl. the packer sets (Elements JSON)
    summ["support_packer_sets"] = len(sets)
    summ["support_packers"] = len(placed)
    summ["support_packer_steel_kg"] = steel_kg
    Q7["summary"] = summ
    qdelta = OrderedDict()
    for k in summ:
        a6, a7 = Q31["summary"].get(k, 0 if k.startswith("support_packer") else None), summ[k]
        qdelta[k] = {"REV6": a6, "REV7": a7,
                     "delta": round(a7 - a6, 2) if isinstance(a6, (int, float)) and isinstance(a7, (int, float)) else None}
    Q7["quantity_delta_REV6_REV7"] = qdelta
    # move the history keys after the new ones in a stable order
    Q7.move_to_end("stage3_2_changes")
    Q7.move_to_end("quantity_delta_REV6_REV7")

    # ------------------------------------------------------------------ elements JSON
    meta = OrderedDict()
    for k, v in meta31.items():
        if k != "elements":
            meta[k] = v
    meta["stage"] = 3.2
    meta["revision"] = "REV7"
    meta["revision_stage3_1"] = "REV6"
    meta["title"] = "Heating and cooling (hydronic) elements - Stage 3.2 (REV7)"
    meta["plan_symbols"] = sorted(set(meta31["plan_symbols"]) | {"PACKER"})
    meta["stage3_2_note"] = ("REV6 records unchanged except the added key 's32' on the supports and pipes of the H10 "
                             "findings; Stage 3.2 packer sets appended (class 'Support Packer Set', parent = support) with "
                             "draw_order after the last Stage 3.1 element, draw_t 1.0, phase 32 and s32_step / s32_t for "
                             "the correction sequence (red marker -> packers -> green marker); data.items = packers with "
                             "kind, pipe, heights, footprint, contact probes and load")
    meta["phases"] = list(meta31["phases"]) + [OrderedDict(
        phase=32, name="Stage 3.2 corrections: support packers / cradles (rule H10)", first_draw_order=total31 + 1,
        elements=len(recs), last_draw_order=total31 + len(recs), draw_t=[1.0, 1.0])]
    nets = OrderedDict((k, list(v)) for k, v in meta31["networks"].items())
    for r in recs:
        nets.setdefault(r["network"], []).append(r["id"])
    meta["networks"] = nets
    elems = []
    for r in meta31["elements"]:
        if r["id"] in f_of_sup:
            xs = f_of_sup[r["id"]]
            r = OrderedDict(r)
            st = set_of_sid.get(r["id"])
            r["s32"] = OrderedDict(findings=[y["fid"] for y in xs], issues=sorted({y["issue"] for y in xs}),
                                   packer_set=st["id"] if st else None,
                                   shared_packers=sorted({placed[u]["id"] for y in xs for u in y["uids"]
                                                          if placed[u]["sid"] != r["id"]}))
        elif r["id"] in f_of_pipe:
            xs = f_of_pipe[r["id"]]
            r = OrderedDict(r)
            r["s32"] = OrderedDict(findings=[y["fid"] for y in xs], issues=sorted({y["issue"] for y in xs}),
                                   packers=sorted({p for y in xs for p in y["packers"]}))
        elems.append(r)
    meta["elements"] = elems + recs

    # ------------------------------------------------------------------ corrections JSON
    detect0 = max(fr["detect_order"] for fr in J31["findings"])
    findings_new = []
    for n, x in enumerate(f32, 1):
        g = x["x"]
        bb = S3.rnd(g["se"]["bbox"])
        q = g["p"] + g["u"] * g["off"]
        findings_new.append(OrderedDict(
            id=x["fid"], issue=x["issue"], detect_order=detect0 + n, rule="H10", element=g["e"]["id"],
            element_key=g["e"]["key"], type="Pipe", level=g["level"], wing=g["wing"], network=g["e"].get("network"),
            clash=None, other=g["se"]["id"], other_kind="Pipe Support", other_type=g["se"]["type"],
            measured=g["gap"], limit=S31.LP_GAP, unit="m",
            detail="air between the insulation underside and the support steel (Stage 3.1 check S31-OBS-001)",
            point=S3.rnd((q.x, q.y, g["zb0"]), 4), bbox=bb, circle_rev0=None,
            circle_detected=S3.circle_2d(bb, g["level"]), status=x["status"], detected_in="REV6", detected_stage=3.2,
            resolved_in="REV7" if x["status"] == "RESOLVED" else None,
            resolved_stage=3.2 if x["status"] == "RESOLVED" else None,
            actions=[act_of_set[s_] for s_ in x["sets"]] if x["status"] == "RESOLVED" else [],
            packers=x["packers"], packer_how=x["how"], measured_rev7=x["after"], measured_rev7_s31_scan=x["after_s31"],
            note=(f"Stage 3.2: {len(x['packers'])} packer(s) {', '.join(x['packers'])}; air at REV7 "
                  f"{(x['after'] or 0) * 1000:.1f} mm") if x["status"] == "RESOLVED" else
                 ("Stage 3.2 open: " + "; ".join(x["fail"]))[:600],
            marker_rev0=None, marker_open_s32=x["marker_open"], marker_final=x["marker_final"]))
    issues = list(J31["issues"])
    for (lvl, wing), ni in issue_of.items():
        xs = [y for y in f32 if y["issue"] == ni["id"]]
        st_ = [y["status"] for y in xs]
        issues.append(OrderedDict(
            id=ni["id"], rule="H10", rule_name=H10["name"], level=lvl, wing=wing, subject="supports",
            findings=ni["findings"], introduced="REV6", introduced_stage=3.2,
            detected_by="rule H10 (Stage 3.1 load-path check adopted)",
            status="UNRESOLVED" if "UNRESOLVED" in st_ else "RESOLVED", counts={s: st_.count(s) for s in sorted(set(st_))},
            worst_measured=max(y["x"]["gap"] for y in xs), limit=S31.LP_GAP, unit="m",
            worst_measured_final=max([y["after"] or 0 for y in xs if y["status"] != "RESOLVED"], default=None),
            supports=len({y["x"]["se"]["id"] for y in xs}),
            title=f"{lvl} {wing}: {len(xs)} x support load-path gap at {len({y['x']['se']['id'] for y in xs})} supports",
            marker_open_s32=marker_names[ni["id"]]["open"], marker_resolved_s32=marker_names[ni["id"]]["resolved"],
            marker_unresolved_s32=marker_names[ni["id"]]["unresolved"]))
    findings = list(J31["findings"]) + findings_new
    st_all = Counter(fr["status"] for fr in findings)
    n_res = sum(1 for x in f32 if x["status"] == "RESOLVED")
    c31 = J31["counters"]
    unresolved_rows = [{"id": x["fid"], "level": x["x"]["level"], "pipe": x["x"]["e"]["id"],
                        "support": x["x"]["se"]["id"], "gap_mm": round(x["x"]["gap"] * 1000, 1),
                        "after_mm": round((x["after"] or 0) * 1000, 1),
                        "reason": "; ".join(x["fail"])[:300]}
                       for x in f32 if x["status"] != "RESOLVED"]
    br6 = OrderedDict(J31["validation_rounds"][-1]["findings_by_rule"])
    br6["H10"] = len(gaps)
    br7 = OrderedDict((k, 0) for k in J31["validation_rounds"][-1]["findings_by_rule"])
    br7["H10"] = len(gaps) - n_res
    rounds32 = [
        OrderedDict(round=c31["validation_rounds"] + 1, revision="REV6", stage=3.2,
                    scope="H10 support load path (S31-OBS-001 adopted as a rule)", elements=total31,
                    findings_total=len(gaps), findings_by_rule=br6, clash_pairs_tested=None, actions=len(sets),
                    actions_by_kind={"support_packers": len(sets)}, load_path=OrderedDict(
                        (k, lp0[k]) for k in ("pairs", "pairs_in_contact", "pairs_gap_gt_1mm", "max_gap_mm")),
                    note="H1-H9 as Stage 3.1 REV6 (0 findings)"),
        OrderedDict(round=c31["validation_rounds"] + 2, revision="REV7", stage=3.2,
                    scope="H10 + Stage 3.2 object-level checks (contact, hard / containment / soft, support overlap, "
                          "loads)", elements=total31 + len(recs), findings_total=len(gaps) - n_res,
                    findings_by_rule=br7, clash_pairs_tested=clash["candidate_pairs_tested"], actions=0,
                    actions_by_kind={}, load_path=OrderedDict(
                        (k, lp7[k]) for k in ("pairs", "pairs_in_contact", "pairs_gap_gt_1mm", "max_gap_mm")),
                    contacts=OrderedDict((k, contacts[k]) for k in ("packers", "probes", "bottom_ok", "top_ok")),
                    clash=OrderedDict((k, clash[k]) for k in ("hard", "containment", "soft")),
                    note="H1-H9 not re-executed: inputs proven unchanged (element records and object digests)")]
    dups = [p for p in so_pairs if p["duplicate"]]
    others = [p for p in so_pairs if not p["duplicate"]]
    obs_dup = OrderedDict(
        id="S32-OBS-001", status="OPEN" if dups else "NONE", status_uk="відкрите - потрібне ваше рішення",
        category="duplicate Stage 3 supports (overlapping identical objects)",
        detected_in="REV6 - Stage 3.2 support-vs-support check (not part of Stage 3 rule H3)",
        pairs=dups,
        summary=(f"{len(dups)} pairs of identical supports intersect each other (centres "
                 f"{', '.join(str(p['centre_distance_m']) for p in dups)} m apart): "
                 + "; ".join(f"{p['a']} / {p['b']} (along {p['along_m'][0]} / {p['along_m'][1]} m)" for p in dups)),
        cause="Stage 3 support placement put two identical stands 10 mm apart on the same roof run - one physical "
              "stand modelled twice",
        handling="kept unchanged (no Stage 3 element is changed); one cradle centred between the two stands bears "
                 "fully on both (9 / 9 probes on each) and closes the gap of both pipe-support contacts",
        proposal=f"delete the second stand of each pair (Stage 3 element change - needs your approval; quantities: "
                 f"supports -{len(dups)})",
        effect=f"supports count +{len(dups)} in Stage 3 quantities; no effect on spans (H7), loads or hydraulics")
    cat_of = lambda p: ("trapeze" if p["type_a"].startswith("Trapeze") and p["type_b"].startswith("Trapeze")
                        else "roof stand" if "-RF-" in p["a"] and "-RF-" in p["b"] else "other")
    groups = OrderedDict()
    for p in others:
        groups.setdefault(cat_of(p), []).append(p)
    gtxt = {
        "trapeze": ("coinciding trapeze hangers of two pipe bundles (riser exits, upper / lower tier) - rods and "
                    "channels intersect", "one two-tier trapeze with shared rods per location, or re-spaced hangers "
                    "after a span (H7) re-check"),
        "roof stand": ("roof pipe stands at bends / adjacent segments and stand vs header stand - posts or arms "
                       "intersect", "merge each pair into one stand, or move one along its run after a span (H7) "
                       "re-check"),
        "other": ("other intersecting supports", "review case by case")}
    obs_int = OrderedDict(
        id="S32-OBS-002", status="OPEN" if others else "NONE", status_uk="відкрите - потрібне ваше рішення",
        category="intersecting Stage 3 supports (pre-existing; support vs support is not checked by Stage 3 rule H3)",
        detected_in="REV6 - Stage 3.2 support-vs-support check",
        pairs=others,
        groups=[OrderedDict(category=k, pairs=len(v), description=gtxt[k][0], proposal=gtxt[k][1],
                            examples=[f"{p['a']} / {p['b']} ({p['centre_distance_m']} m)" for p in v[:6]])
                for k, v in groups.items()],
        summary=(f"{len(others)} pairs of different Stage 3 supports intersect: "
                 + "; ".join(f"{len(v)} x {k}" for k, v in groups.items())) if others else
                "no other support intersects another",
        handling="kept unchanged (Stage 3 elements are not changed by Stage 3.2); each packer bears on its own "
                 "support and is checked against every other support (hard / containment / soft, section 5)",
        proposal="; ".join(f"{k}: {gtxt[k][1]}" for k in groups) + " - Stage 3 element changes, need your approval",
        effect="geometry coordination only: no effect on the load path (each pipe-support contact is closed by its "
               "own packer), spans (H7) or hydraulics")
    obs31_new = OrderedDict(obs31)
    obs31_new["status_stage3_1"] = obs31["status"]
    obs31_new["status"] = "CLOSED" if n_res == len(gaps) else "PARTLY CLOSED"
    obs31_new["status_uk"] = "закрите (варіант A, Stage 3.2)" if n_res == len(gaps) else "частково закрите"
    obs31_new["decision"] = "option A chosen by the client; implemented in Stage 3.2 as rule H10 findings S32-F-*"
    obs31_new["closed_by"] = OrderedDict(stage=3.2, revision="REV7", findings=f"S32-F-00001..S32-F-{len(gaps):05d}",
                                         resolved=n_res, unresolved=len(gaps) - n_res, packer_sets=len(sets),
                                         packers=len(placed))
    counters = OrderedDict(c31)
    counters.update(OrderedDict(
        validation_rounds=c31["validation_rounds"] + 2, final_revision="REV7", stage=3.2,
        issues_total=len(issues), new_findings=c31["new_findings"] + len(gaps), new_findings_stage3_2=len(gaps),
        new_resolved=c31["new_resolved"] + n_res, new_unresolved=c31["new_unresolved"] + len(gaps) - n_res,
        findings_total=len(findings), findings_total_stage3_1=c31["findings_total"],
        resolved=st_all["RESOLVED"] + st_all["RESOLVED_PENDING_STRUCTURAL_APPROVAL"],
        resolved_pending_approval=st_all["RESOLVED_PENDING_STRUCTURAL_APPROVAL"], unresolved=st_all["UNRESOLVED"],
        status_counts=dict(sorted(st_all.items())), findings_final=len(gaps) - n_res, findings_by_rule_final=br7,
        h10_findings_rev6=len(gaps), h10_issues=len(issue_of), h10_resolved=n_res, h10_unresolved=len(gaps) - n_res,
        corrections_applied=c31["corrections_applied"] + len(sets), corrections_applied_stage3_2=len(sets),
        proposed_openings=c31["proposed_openings"], proposed_openings_approved=0, anchors_to_confirm=96,
        elements=total31 + len(recs), elements_added_stage3_2=len(recs), support_packer_sets=len(sets),
        support_packers=len(placed), support_packer_steel_kg=steel_kg,
        observations_open=sum(1 for o in (obs_dup, obs_int) if o["status"] == "OPEN") +
        (0 if n_res == len(gaps) else 1), observations_closed=1 if n_res == len(gaps) else 0,
        load_path_pairs=lp7["pairs"], load_path_gaps_gt_1mm=lp7["pairs_gap_gt_1mm"],
        load_path_max_gap_mm=lp7["max_gap_mm"], load_path_gaps_gt_1mm_rev6=lp0["pairs_gap_gt_1mm"]))
    openings = J31["proposed_openings"]
    if openings.get("approved") != 0 or any(o.get("approved") for o in openings["register"]):
        raise RuntimeError("Stage 3.1 openings register shows an approval - not expected")

    # ------------------------------------------------------------------ integrity
    sc["HBC_Stage"] = STAGE
    after = snapshot32()
    integ = compare32(before, after, set(k for k, v in vis_prev.items()))
    integ["baseline_digest"] = baseline
    integ["stage3_2_objects"] = len(own32_objects())
    integ["stage3_2_cameras"] = 1 if cam else 0
    integ["records_unchanged"] = records_digest(meta["elements"][:total31], drop=("s32",)) == rec_digest0
    integ["register_unchanged"] = hashlib.sha1(json.dumps([J31["findings"], J31["issues"],
                                                           J31["actions"]]).encode()).hexdigest() == reg_digest0
    integ["stage1_objects"] = len(bpy.data.collections[S3.STAGE1_ROOT].all_objects)
    integ["bwo_modifiers"] = sum(1 for ob in bpy.data.objects for m in ob.modifiers if m.name.startswith(S3.BWO_PREFIX))
    integ["intact"] = bool(integ["intact"] and integ["records_unchanged"] and integ["register_unchanged"])
    log(f"integrity: intact={integ['intact']} ({integ['objects_checked']} objects; records unchanged "
        f"{integ['records_unchanged']}; snapshot {after['seconds']} s)")

    # ------------------------------------------------------------------ outputs
    run = OrderedDict(date=time.strftime("%Y-%m-%d %H:%M"),
                      script=os.path.basename(__file__) if "__file__" in globals() else
                      "horizon_bc_stage3_2_support_gap_corrections.py",
                      stage3_1_script=os.path.basename(p31), stage3_1_script_sha1=sha31,
                      stage3_script=os.path.basename(s3_path), stage3_script_sha1=s3_sha, blender=bpy.app.version_string,
                      input=os.path.basename(bpy.data.filepath), rolled_back_previous_stage3_2=rolled, seconds=None)
    views = [{"camera": ob.name, "view": k, "mode": ob.get("HYD_view_mode", "-"),
              "file": re.sub(r"^HBC_S31?_", "HBC_S32_", ob.get("HYD_render_file", "-") or "-")}
             for k, ob in collect_cams32().items()]
    design_rows = OrderedDict()
    for (k, l), v in sorted(sizes.items()):
        design_rows[f"{k} packer, {l} mm long"] = f"{v} pcs"
    design_rows["cradle on the saddle (insulation -> saddle)"] = \
        f"{sum(1 for pk in placed if pk['kind'] == 'cradle' and pk.get('below_mat', 0) != 0)} pcs"
    design_rows["cradle on the support steel (insulation -> channel / arm)"] = \
        f"{sum(1 for pk in placed if pk['kind'] == 'cradle' and pk.get('below_mat', 0) == 0)} pcs"
    design_rows["flat packer (saddle -> channel / arm)"] = f"{kinds.get('flat', 0)} pcs"
    design_rows["shared cradle (overlapping duplicate stands, S32-OBS-001)"] = f"{pq['shared_cradles']} pcs"
    design_rows["width (all packers)"] = "; ".join(f"{k:.2f} x r: {v}" for k, v in sorted(Counter(pk["wf"] for pk in placed).items()))
    run["seconds"] = round(time.time() - t_start, 1)
    obs31_summary = (f"{obs31['pairs']} contacts, {obs31['pairs_gap_gt_1mm']} gaps > 1 mm, max {obs31['max_gap_mm']} mm, "
                     f"{obs31['supports_with_gap']} supports with a gap")
    R = OrderedDict(
        run=run, counters=counters, lp_before=lp0, lp_after=lp7, reproduced=reproduced, mirror_before_ok=mirror_ok,
        obs31_summary=obs31_summary, equivalence=equivalence, cross_check=cross, n_sets=len(sets),
        residual=residual, mirror7_ok=mirror7_ok,
        n_packers=len(placed), kinds=kinds, steel_kg=steel_kg, contacts=contacts, clash=clash,
        support_overlap={"supports": len(so_items), "pairs": len(so_pairs), "detail": so_pairs}, loads=loads,
        design_rows=design_rows, height_classes=pq["gap_filled_mm"], by_level=by_level, by_support_type=by_type,
        design_seconds=design_s, unresolved_rows=unresolved_rows, rounds32=rounds32, obs_dup=obs_dup, obs_int=obs_int,
        design_failures=len(unres),
        obs31_status=f"{obs31_new['status']} - {obs31_new['decision']}", qdelta=qdelta, pq=pq, integrity=integ,
        markers=markers, visibility=visibility, views=views)
    J = OrderedDict()
    for k, v in J31.items():
        J[k] = v
    J["stage"] = 3.2
    J["title"] = "Heating and cooling (hydronic) design validation and corrections - Stage 3.2 support gap corrections"
    J["run"] = run
    J["run_stage3_1"] = J31["run"]
    J["revisions"] = list(J31["revisions"]) + [OrderedDict(
        rev=7, label="REV7", stage=3.2, elements=total31 + len(recs),
        source="Stage 3.2: REV6 + support packer sets for the H10 load-path gaps (option A of S31-OBS-001)",
        elements_text=TXT32["elements"], quantities_text=TXT32["quantities"])]
    rules = OrderedDict((k, OrderedDict(v)) for k, v in J31["rules"].items())
    rules["H10"] = H10
    J["rules"] = rules
    J["rules_stage3_2"] = OrderedDict(
        packer_acceptance=[f"bottom face bearing on a horizontal support top face at 9/9 probes (tolerance {TOL} m)",
                           "top face on the insulation polygon of the carried pipe (cradle) or the saddle underside "
                           "(flat packer) at 9/9 probes", f"insulation polygon from the pipe mesh matches the scanned "
                           f"underside within {PROFILE_TOL} m", f"no penetration deeper than {INSET} m into structure, "
                           "ductwork, any hydronic element (incl. the carried pipe and its support), reserved zones or "
                           "another packer; an interior point (centre column, mid height) not inside any solid",
                           f">= {CLEARANCE} m soft clearance (Stage 3 H3 convention)"],
        sizes_tried=OrderedDict(half_length_m=list(PK_TL), half_width_x_insulation_radius=list(PK_WN)),
        rev7_checks=["H10 with S31.load_path_check (interval form, equivalence proven on all REV6 pairs)",
                     "H10 cross-check with the unmodified S31._air_to_steel (packers 2 um clear of their contact faces "
                     "in the check representation)", "contact probes on the saved meshes",
                     "hard / containment / soft clash of the saved meshes", "support vs support intersection",
                     "bearing pressure and added dead load"],
        numerical_conventions=OrderedDict(contact_tolerance_m=TOL, clash_inset_m=INSET, probe_edge_m=EDGE,
                                          interval_adjacency_m=IV_EPS, cross_check_separation_m=SEP),
        assumptions=OrderedDict(insulation_insert_allowable_kPa=INSERT_BEARING_KPA, steel_fy_MPa=STEEL_FY_MPA,
                                steel_density=STEEL_RHO, tributary_length="H7 span criterion of the pipe size"))
    J["validation_rounds"] = list(J31["validation_rounds"]) + rounds32
    J["counters"] = counters
    J["counters_stage3_1"] = c31
    J["issues"] = issues
    J["findings"] = findings
    J["actions"] = list(J31["actions"]) + actions
    J["proposed_openings"] = openings
    J["open_approvals"] = OrderedDict(
        proposed_openings=OrderedDict(count=openings["count"], approved=0, status=S31.STATUS_OPENINGS,
                                      status_uk=S31.STATUS_OPENINGS_UK, findings_pending=st_all[
                                          "RESOLVED_PENDING_STRUCTURAL_APPROVAL"]),
        anchors=OrderedDict(count=96, item="post-installed M10 anchors of the 24 Stage 3.1 beam-mounted hanger sets",
                            status=STATUS_ANCHORS, status_uk=STATUS_ANCHORS_UK, confirmed=0,
                            note=J31.get("stage3_1", {}).get("anchor_note")),
        stage3_2="packers add no fixing to the structure and no approval item")
    J["observations"] = [obs31_new if o["id"] == "S31-OBS-001" else o for o in J31["observations"]] + \
        [o for o in (obs_dup, obs_int) if o["status"] == "OPEN"]
    ec = OrderedDict(J31["element_changes"])
    ec["stage3_2"] = OrderedDict(added=[r["id"] for r in recs], modified=[], removed=[],
                                 note="existing elements unchanged; packer sets added as new elements (IDs continue "
                                      "the sequence, parent = support)")
    J["element_changes"] = ec
    qc = OrderedDict()
    for k, v in qdelta.items():
        old = J31["quantity_changes"]["summary"].get(k, {})
        qc[k] = OrderedDict(REV0=old.get("REV0"), REV5=old.get("REV5"), REV6=v["REV6"], REV7=v["REV7"],
                            delta_REV6_REV7=v["delta"])
    J["quantity_changes"] = {"summary": qc}
    J["integrity"] = integ
    J["integrity_stage3_1"] = J31["integrity"]
    ad = OrderedDict(J31["animation_data"])
    ad["marker_collections"] = OrderedDict(list(ad["marker_collections"].items()) + [
        ("open_rev6_stage3_2", COLL32["OPEN"]), ("resolved_rev7_stage3_2", COLL32["RESOLVED"]),
        ("unresolved_rev7_stage3_2", COLL32["UNRESOLVED"])])
    ad["default_visibility"] = OrderedDict((k, {"excluded": True}) for k in visibility)
    ad["status_counts"] = dict(sorted(st_all.items()))
    ad["findings_timeline"] = list(ad.get("findings_timeline", [])) + [
        {"round": r["round"], "revision": r["revision"], "stage": 3.2, "findings": r["findings_total"],
         "by_rule": r["findings_by_rule"]} for r in rounds32]
    seq = []
    for st in sets:
        xs = [y for y in f32 if st["id"] in y["sets"]]
        pks = [placed[u] for u in st["uids"]]
        seq.append(OrderedDict(
            step=st["step"], t=st["rec"]["s32_t"], level=st["level"], wing=st["wing"], support=st["support"],
            support_type=st["support_type"], packer_set=st["id"], object=st["object"],
            findings=[y["fid"] for y in xs], issues=sorted({y["issue"] for y in xs}),
            marker_open=xs[0]["marker_open"] if xs else None, marker_resolved=xs[0]["marker_final"] if xs else None,
            focus_point=S3.rnd([(st["bb"][k] + st["bb"][k + 3]) / 2 for k in range(3)]),
            gaps_before_mm=[round(y["x"]["gap"] * 1000, 1) for y in xs],
            gaps_after_mm=[round((y["after"] or 0) * 1000, 1) for y in xs],
            packers=[OrderedDict(id=p["id"], kind=p["kind"], bbox=S3.rnd(p["bb"], 4)) for p in pks],
            action=act_of_set[st["id"]]))
    ad["stage3_2"] = OrderedDict(
        note="after the Stage 3.1 sequence: show the REV6 H10 red markers (HYD_85, one outline per support), then per "
             "step draw the packer set (draw_order / s32_step) and switch its supports to green (HYD_86); unresolved "
             "stay red (HYD_87)",
        detect_order=[x["fid"] for x in f32], sequence=seq, camera=cam.name if cam else None,
        draw_order_first=total31 + 1,
        counters_before=OrderedDict(load_path_gaps=lp0["pairs_gap_gt_1mm"], contacts=lp0["pairs"],
                                    in_contact=lp0["pairs_in_contact"]),
        counters_after=OrderedDict(load_path_gaps=lp7["pairs_gap_gt_1mm"], in_contact=lp7["pairs_in_contact"],
                                   packer_sets=len(sets), packers=len(placed), steel_kg=steel_kg,
                                   findings_final=counters["findings_final"], unresolved=counters["unresolved"]))
    ad["cameras"] = OrderedDict(list(ad.get("cameras", {}).items()) + ([("s32_packer_L03", cam.name)] if cam else []))
    ad["renders"] = []
    J["animation_data"] = ad
    J["stage3_2"] = OrderedDict(
        decision="option A of S31-OBS-001 (client): packers / cradles as new elements, existing elements unchanged",
        reproduction=OrderedDict(official=OrderedDict((k, lp0[k]) for k in ("summary", "pairs", "pairs_gap_gt_1mm",
                                                                             "max_gap_mm")),
                                 matches_S31_OBS_001=reproduced, per_pair_mirror_matches=mirror_ok,
                                 interval_equivalence=equivalence),
        rev7=OrderedDict(official=OrderedDict((k, lp7[k]) for k in ("summary", "pairs", "pairs_in_contact",
                                                                     "pairs_gap_gt_1mm", "max_gap_mm", "gaps_by_type",
                                                                     "worst")),
                         per_pair_mirror_matches=mirror7_ok, residual_air_le_1mm=residual,
                         cross_check_unmodified_s31_scan=cross),
        contacts=contacts, clash=clash, support_overlap=R["support_overlap"], loads=loads,
        design=OrderedDict(seconds=design_s, packers=len(placed), sets=len(sets), unresolved=unresolved_rows,
                           sizes=pq["by_size"]),
        detail_camera=cam_info,
        support_types_skipped=dict(typ_skip))
    texts = OrderedDict()
    texts["elements"] = S3.elements_json(meta)
    texts["quantities"] = json.dumps(Q7, indent=1) + "\n"
    texts["corrections"] = json.dumps(J, indent=1, default=str) + "\n"
    texts["report"] = report32(R, s31_report)
    for k, body in texts.items():
        t = bpy.data.texts.get(TXT32[k]) or bpy.data.texts.new(TXT32[k])
        t.from_string(body)
    sc["HBC_Stage"] = STAGE
    sc["HBC_S32_Elements"] = total31 + len(recs)
    sc["HBC_S32_PackerSets"] = len(sets)
    sc["HBC_S32_Packers"] = len(placed)
    sc["HBC_S32_H10_Gaps_REV6"] = len(gaps)
    sc["HBC_S32_H10_Gaps_REV7"] = lp7["pairs_gap_gt_1mm"]
    sc["HBC_S32_Unresolved"] = counters["unresolved"]
    sc["HBC_S32_Baseline"] = baseline

    out = a["out"]
    if out is None and bpy.app.background:
        base = os.path.dirname(bpy.data.filepath) if bpy.data.filepath else os.getcwd()
        out = os.path.join(base, DEFAULT_OUT)
    base_dir = os.path.dirname(os.path.abspath(out)) if out else (os.path.dirname(bpy.data.filepath) or os.getcwd())
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base_dir, REPORT_DIR)
    if out:
        arch = os.path.join(rep_dir, ARCHIVE_DIR)
        os.makedirs(arch, exist_ok=True)
        for k in ("elements", "quantities", "corrections", "report"):          # Stage 3.1 versions (REV6) kept
            with open(os.path.join(arch, T31[k]), "w", encoding="utf-8") as fh:
                fh.write(bpy.data.texts[T31[k]].as_string())
        for k, body in texts.items():
            with open(os.path.join(base_dir, OUT_FILES[k]), "w", encoding="utf-8") as fh:
                fh.write(body)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(out))
        log(f"saved {out}")
    log(f"done in {time.time() - t_start:.1f} s: H10 gaps {len(gaps)} -> {lp7['pairs_gap_gt_1mm']}, packer sets "
        f"{len(sets)}, packers {len(placed)}, unresolved (all findings) {counters['unresolved']}")
    return R


if __name__ == "__main__":
    main()
