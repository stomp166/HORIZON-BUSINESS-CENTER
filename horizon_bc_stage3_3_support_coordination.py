"""
HORIZON BUSINESS CENTER - STAGE 3.3 - FINAL SUPPORT COORDINATION
================================================================
AI-assisted engineering demonstration model - NOT a construction design.

Continues the Stage 3.2 model (HORIZON_BC_STAGE_03_2.blend) and closes the two observations Stage 3.2 left open:
  S32-OBS-001  2 pairs of duplicate Stage 3 roof stands (one physical stand modelled twice, 10 mm apart)
  S32-OBS-002  33 pairs of different Stage 3 supports whose saved meshes intersect
                 (24 coinciding trapeze hangers of two pipe bundles at the riser exits, 9 roof stand pairs)

Nothing of Stage 1, Stage 2 / 2.1 or the building structure is edited and no pipe, fitting, valve or equipment
object is touched. Superseded supports (and the Stage 3.2 packer sets bearing on them) are NOT deleted: they are
moved, unchanged, into the hidden collection HYD_33_SUPERSEDED_REV7 for the BEFORE / AFTER animation (their original
collections are stored for the re-run rollback). Everything new is tagged HBC_Stage = 3.3 and lives in the HYD_33_*
and HYD_88..90 collections and in the HBC_S33_* text blocks.

Corrections (REV8 = REV7 + Stage 3.3)
-------------------------------------
- duplicate stand pairs: the second stand of each pair is superseded; the remaining stand gets a new packer set
  centred on it (the Stage 3.2 cradle was centred between the two stands and shared by both)
- coinciding trapeze pairs (E bundle lower tier, W bundle upper tier): replaced by one two-tier trapeze per
  location, built with the Stage 3 builders (lower tier = the unchanged Stage 3 trapeze geometry, verified vertex
  by vertex against the saved mesh; upper channel, nuts and saddles on the same two M10 rods)
- roof stand pairs: stands of one run segment closer than 0.15 m are one physical stand (merged: the second is
  superseded); every other pair is separated by moving one Stage 3 single-post stand (never a header stand) along
  its own straight pipe in 10 mm steps (up to 0.50 m), or to the other side of the pipe, cheapest first
- new packers for every new / re-supported pipe-support contact (Stage 3.2 Designer, unchanged criteria)

Checks (scoped as instructed: the 35 pairs and every changed element; the rest of the model proven unchanged by
checksums - the full check of all stages is planned for Stage 07)
- H11 support vs support (new rule = the Stage 3.2 support_overlaps criterion: saved meshes must not intersect),
  plus a 25 mm clearance target between every new support and any other support
- Stage 3 rule H3 for each new support (hard body, containment, 25 mm envelope) against structure, ductwork and
  every active hydronic element, plus a 0.2 mm-inset hard test of the exact mesh against everything incl. the
  carried pipes, packers and reserved zones; the saved mesh is verified identical to the checked geometry
- strict H7 support spacing (Stage 3.1 criterion, no tolerance) on every run touched, BEFORE (REV7) and AFTER (REV8);
  the record-based H7 implementation first reproduces the 24 REV5 strict findings of Stage 3.1
- H10 load path (Stage 3.1 algorithm in the Stage 3.2 interval form + the unmodified ray scan cross-check),
  packer contact probes and packer clashes (Stage 3.2 functions)
- load transfer: rod / fixing loads of the two-tier hangers, tributary loads of moved stands, packer bearing

Run (Blender 5.3.1):
    blender -b HORIZON_BC_STAGE_03_2.blend -P horizon_bc_stage3_3_support_coordination.py
    blender -b -P horizon_bc_stage3_3_support_coordination.py -- --in HORIZON_BC_STAGE_03_2.blend
            [--out HORIZON_BC_STAGE_03_3.blend] [--reports <dir>] [--s32 <script>] [--s31 <script>] [--s3 <script>]
The Stage 3.2, 3.1 and 3 scripts must be next to this script, next to the .blend or given explicitly. Re-running on
a Stage 3.3 file rolls the previous Stage 3.3 run back first (superseded objects return to their collections) and
rebuilds it identically. This script never renders while building. Local renders (no rebuild, .blend not modified,
issue markers and superseded geometry hidden):
    blender -b HORIZON_BC_STAGE_03_3.blend -P horizon_bc_stage3_3_support_coordination.py -- --render-only
            [--samples N] [--res 1920x1080] [--views building,floor_L03,s33_twotier_L03,...] [--dry-run]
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
from mathutils.kdtree import KDTree
from bpy_extras.object_utils import world_to_camera_view

# =============================================================================
# 0. CONFIGURATION
# =============================================================================
STAGE = 3.3
S32_SCRIPT = "horizon_bc_stage3_2_support_gap_corrections.py"
S31_SCRIPT = "horizon_bc_stage3_1_heating_cooling_corrections.py"
S3_SCRIPT = "horizon_bc_stage3_heating_cooling.py"
DEFAULT_IN = "HORIZON_BC_STAGE_03_2.blend"
DEFAULT_OUT = "HORIZON_BC_STAGE_03_3.blend"
REPORT_DIR = "HBC_Stage3_3_Reports"
ARCHIVE_DIR = "Stage3_2_REV7_archive"
LOG = "[S33]"

TXT33 = OrderedDict([
    ("elements", "HBC_S33_HeatingCooling_Elements.json"),
    ("quantities", "HBC_S33_HeatingCooling_Quantities.json"),
    ("corrections", "HBC_S33_HeatingCooling_Corrections.json"),
    ("report", "HBC_S33_HeatingCooling_ValidationReport.txt"),
])
OUT_FILES = OrderedDict([
    ("elements", "HBC_HeatingCooling_Elements.json"),
    ("quantities", "HBC_HeatingCooling_Quantities.json"),
    ("corrections", "HBC_HeatingCooling_Corrections.json"),
    ("report", "HBC_HeatingCooling_ValidationReport.txt"),
])
COLL33 = OrderedDict([
    ("ROOT", "HYD_33_STAGE3_3_SUPPORT_COORDINATION"),
    ("SUPERSEDED", "HYD_33_SUPERSEDED_REV7"),
    ("VIEW", "HYD_33_VIEWS"),
    ("OPEN", "HYD_88_S33_SUPPORTS_OPEN_REV7"),
    ("RESOLVED", "HYD_89_S33_SUPPORTS_RESOLVED_REV8"),
    ("UNRESOLVED", "HYD_90_S33_SUPPORTS_UNRESOLVED_REV8"),
])
SUP_COLL = "HYD_33_{code}_SUPPORTS_REV8"
SUP_RE = r"^HYD_33_[A-Z0-9]+_SUPPORTS_REV8$"
PK_COLL = "HYD_33_{code}_SUPPORT_PACKERS"
PK_RE = r"^HYD_33_[A-Z0-9]+_SUPPORT_PACKERS$"

TRAPEZE = "Trapeze Hanger (2 x M10 rod, 41x41 channel)"
TWO_TIER = "Trapeze Hanger, two-tier (2 x M10 rod, 2 x 41x41 channel)"
POST_STAND = "Roof Pipe Stand (single post, arm)"
HEADER_STAND = "Header Stand (2 posts, 41x41 channel)"
PACKER_TYPE = "Support Packer Set (galvanised steel flat packers / cradles)"
PACKER_SIZE = "galvanised steel, fitted to the measured air gap"

MOVE_STEP = 0.01          # roof stand shift search step (m)
MOVE_MAX = 0.50           # largest shift along its pipe (m)
FLIP_COST = 0.30          # a stand moved to the other side of its pipe costs as much as a 0.30 m shift
MERGE_MAX = 0.15          # stands of one run segment closer than this carry the same pipe point: one stand
FORBID_VALVE = 0.06       # Stage 3 stand placement: clear of valves / tees by 60 mm
ARM_MARGIN = 0.005        # stand arm (41 mm) fully under one straight pipe element, +5 mm
REBUILD_TOL = 5e-5        # builder geometry vs saved mesh (float32 storage)
CLEARANCE = 0.025         # Stage 3 H3 soft clearance; also the support-to-support target of new supports
INSET = 0.0002            # exact-mesh hard test: every face 0.2 mm inside (contact faces coincide by design)
SEP = 2e-6
STEEL_RHO = 7850.0
G = 9.81

H11 = OrderedDict(
    name="Support vs support intersection", unit="m",
    criterion="the saved meshes of two active supports (trapezes, two-tier trapezes, clevis / riser clamps, wall / "
              "parapet brackets, roof / header stands, Stage 3.1 beam-mounted hangers) do not intersect",
    basis="Stage 3.2 support-vs-support check (S32-OBS-001 / S32-OBS-002) adopted as a rule in Stage 3.3; "
          "algorithm S32.support_overlaps (surface intersection of the saved meshes), unchanged",
    design_target_stage3_3=f">= {CLEARANCE * 1000:.0f} mm between every new Stage 3.3 support and any other support "
                           "(25 mm envelope of the Stage 3 H3 convention) - stricter than H11, applied to new supports")
H7S = OrderedDict(
    name="Support spacing (strict)", unit="m",
    criterion="every horizontal span between consecutive supports (run ends, vertical drops / rises and riser clamps "
              "are fixed points) <= Stage 3 support_spacing(DN) of the smaller pipe of the span, no tolerance",
    basis="Stage 3.1 strict H7 (REV5 findings S31 rev5_strict_findings); record-based implementation in Stage 3.3, "
          "proven by reproducing the 24 REV5 strict findings")
STATUS_RODS = "TO BE CONFIRMED - SUPPORT SUBMITTAL (TWO-TIER HANGER RODS AND SOFFIT FIXINGS)"
STATUS_RODS_UK = "потребує підтвердження (тяги та кріплення дворівневих підвісів)"
RUN_CLASSES = ("Pipe", "Pipe Fitting", "Valve", "Pipe Accessory")
RUN_SYMBOLS = ("PIPE", "ELBOW", "TEE", "REDUCER", "VALVE_ISO", "VALVE_BAL", "VALVE_CTRL", "VALVE_CHK", "STRAINER",
               "END_CAP", "FLEX", "DRAIN", "AAV")

S3 = S31 = S32 = None
DOWN = Vector((0.0, 0.0, -1.0))


def log(msg):
    print(f"{LOG} {msg}", flush=True)


# =============================================================================
# 1. MODULES (unmodified Stage 3.2 -> 3.1 -> 3 scripts)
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
    global S3, S31, S32
    cands = [os.path.abspath(a["s32"])] if a.get("s32") else []
    for d in (script_dir(), os.path.dirname(bpy.data.filepath) if bpy.data.filepath else None, os.getcwd()):
        if d:
            cands.append(os.path.join(d, S32_SCRIPT))
    p32 = next((p for p in cands if os.path.isfile(p)), None)
    if p32 is None:
        raise RuntimeError(f"{S32_SCRIPT} not found (looked in: {', '.join(cands)}); pass --s32 <path>")
    spec = importlib.util.spec_from_file_location("hbc_stage3_2", p32)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)                     # __name__ != "__main__": the Stage 3.2 build does not run
    S32 = mod
    p31, sha31, s3_path, s3_sha = S32.load_modules({"s31": a.get("s31"), "s3": a.get("s3")})
    S31, S3 = S32.S31, S32.S3
    orig = S32.skip_collections

    def skip33():                                    # superseded REV7 supports are not active geometry
        return orig() | {COLL33["SUPERSEDED"]}
    S32.skip_collections = skip33
    return OrderedDict(p32=p32, sha32=sha1_file(p32), p31=p31, sha31=sha31, s3=s3_path, s3_sha=s3_sha)


def is33(v):
    return isinstance(v, (int, float)) and abs(float(v) - STAGE) < 1e-6


def is32(v):
    return isinstance(v, (int, float)) and abs(float(v) - 3.2) < 1e-6


# =============================================================================
# 2. ROLLBACK (re-run safety), COLLECTIONS, OBJECTS
# =============================================================================
def coll33_names():
    names = set(COLL33.values())
    root = bpy.data.collections.get(COLL33["ROOT"])
    if root:
        names |= {c.name for c in root.children_recursive}
    names |= {c.name for c in bpy.data.collections if re.match(SUP_RE, c.name) or re.match(PK_RE, c.name)}
    return names


def own33_objects():
    """Objects created by Stage 3.3 (never the superseded earlier-stage objects parked in HYD_33_SUPERSEDED_REV7)."""
    names = {ob.name for ob in bpy.data.objects if is33(ob.get("HBC_Stage"))}
    for cn in coll33_names() - {COLL33["SUPERSEDED"]}:
        c = bpy.data.collections.get(cn)
        if c:
            names |= {ob.name for ob in c.objects}
    return names


def coll_by_name(cn):
    if cn == "<scene collection>":
        return bpy.context.scene.collection
    return bpy.data.collections.get(cn)


def restore_moved(moved):
    """Superseded objects back into their original collections (exactly the stored membership)."""
    sup = bpy.data.collections.get(COLL33["SUPERSEDED"])
    for name, colls in moved.items():
        ob = bpy.data.objects.get(name)
        if ob is None:
            continue
        for cn in colls:
            c = coll_by_name(cn)
            if c is not None and ob.name not in c.objects:
                c.objects.link(ob)
        if sup is not None and ob.name in sup.objects:
            sup.objects.unlink(ob)


def park_moved(moved):
    sup = bpy.data.collections[COLL33["SUPERSEDED"]]
    for name, colls in moved.items():
        ob = bpy.data.objects[name]
        if ob.name not in sup.objects:
            sup.objects.link(ob)
        for c in list(ob.users_collection):
            if c != sup:
                c.objects.unlink(ob)


def rollback33():
    sc = bpy.context.scene
    found = False
    if sc.get("HBC_S33_moved"):
        restore_moved(json.loads(sc["HBC_S33_moved"]))
        found = True
    sup = bpy.data.collections.get(COLL33["SUPERSEDED"])
    if sup is not None:
        foreign = [ob.name for ob in sup.objects if not is33(ob.get("HBC_Stage"))]
        if foreign:
            raise RuntimeError(f"{COLL33['SUPERSEDED']} holds objects without a stored origin: {foreign[:5]}")
    obs_ = [bpy.data.objects[n] for n in sorted(own33_objects())]
    data = [ob.data for ob in obs_ if ob.data is not None]
    if obs_:
        bpy.data.batch_remove(obs_)
        found = True
    for cn in sorted(coll33_names()):
        c = bpy.data.collections.get(cn)
        if c:
            bpy.data.collections.remove(c)
            found = True
    for t in [t for t in bpy.data.texts if t.name.startswith("HBC_S33_")]:
        bpy.data.texts.remove(t)
        found = True
    orphans = {d.name: d for d in data if d.users == 0}
    for store in (bpy.data.meshes, bpy.data.cameras):
        for d in store:
            if d.users == 0 and d.name.startswith(("HYD_S33_", "CAM_HYD_S33_")):
                orphans[d.name] = d
    if orphans:
        bpy.data.batch_remove(list(orphans.values()))
    prev = sc.get("HBC_S33_prev_visibility")
    if prev:
        for name, state in json.loads(prev).items():
            lc = S3.find_lc(bpy.context.view_layer.layer_collection, name)
            if lc is not None:
                lc.exclude = bool(state)
        found = True
    if "HBC_S33_prev_stage" in sc:
        sc["HBC_Stage"] = sc["HBC_S33_prev_stage"]
        found = True
    for k in [k for k in sc.keys() if k.startswith("HBC_S33_")]:
        del sc[k]
    return found


def build_collections33(levels):
    root = bpy.data.collections[S3.ROOT]
    C = {"ROOT": S3.coll_get(COLL33["ROOT"], root)}
    for code in levels:
        C[("SUP", code)] = S3.coll_get(SUP_COLL.format(code=code), C["ROOT"])
        C[("PK", code)] = S3.coll_get(PK_COLL.format(code=code), C["ROOT"])
    C["SUPERSEDED"] = S3.coll_get(COLL33["SUPERSEDED"], C["ROOT"])
    C["VIEW"] = S3.coll_get(COLL33["VIEW"], C["ROOT"])
    for k in ("OPEN", "RESOLVED", "UNRESOLVED"):
        C[k] = S3.coll_get(COLL33[k], root)
    return C


def marker_collections33():
    return [COLL33[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED")]


def make_object33(name, geo, mats, coll, props=None):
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


def marker33(name, boxes, mat, coll, props):
    geo = S3.Geo()
    for bb in boxes:
        pad = 0.10
        b = [bb[0] - pad, bb[1] - pad, bb[2] - pad, bb[3] + pad, bb[4] + pad, bb[5] + pad]
        S3.outline(geo, b, 0.03)
    ob = make_object33(name, geo, [mat], coll, props)
    ob.hide_render = False
    return ob.name


def obj_name(typ, eid):
    return "HYD_" + "".join(ch for ch in typ.title() if ch.isalnum()) + "_" + eid


# =============================================================================
# 3. INTEGRITY SNAPSHOT (Stage 3.1 method) AND STATE WITHOUT COLLECTIONS
# =============================================================================
def snapshot33():
    t0 = time.time()
    own = own33_objects()
    own_c = coll33_names()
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
             if not t.name.startswith("HBC_S33_")}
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
    scene = {k: str(sc[k]) for k in sc.keys() if not k.startswith(("_", "HBC_S33_"))}
    dup = sorted(n for n in objs if re.search(r"\.\d{3}$", n))
    cams = {ob.name: S31.object_state(ob, cache) for ob in bpy.data.objects if ob.type == "CAMERA" and ob.name not in own}
    return {"objects": objs, "collections": colls, "texts": texts, "materials": mats, "world": world,
            "render": render, "scene": scene, "camera": sc.camera.name if sc.camera else None,
            "duplicate_names": dup, "seconds": round(time.time() - t0, 1), "cameras": cams,
            "counts": {"objects": len(objs), "meshes": len(cache), "materials": len(mats), "texts": len(texts),
                       "collections": len(colls), "cameras": len(cams)}}


def state_nc(ob):
    """S31.object_state without the collection membership (superseded objects change only that)."""
    dd = S31.mesh_digest(ob.data, {}) if ob.type == "MESH" else None
    mods = [[m.name, m.type, m.show_viewport, m.show_render] for m in ob.modifiers]
    props = {k: str(ob[k]) for k in ob.keys() if not k.startswith("_")}
    st = [ob.type, ob.data.name if ob.data else None, dd, [round(c, 5) for r in ob.matrix_basis for c in r],
          [round(c, 5) for r in ob.matrix_parent_inverse for c in r], ob.rotation_mode,
          ob.parent.name if ob.parent else None, props, ob.hide_render, ob.hide_viewport, ob.hide_select,
          ob.display_type, mods]
    return hashlib.sha1(json.dumps(st, sort_keys=True, default=str).encode()).hexdigest()


def records_digest(elems, drop=()):
    h = hashlib.sha1()
    for e in elems:
        h.update(json.dumps({k: v for k, v in e.items() if k not in drop}, sort_keys=True).encode())
    return h.hexdigest()


# =============================================================================
# 4. GEOMETRY: SUPPORT PARAMETERS FROM THE SAVED MESHES, STAGE 3 BUILDERS
# =============================================================================
def vec2(t):
    return Vector((float(t[0]), float(t[1]), 0.0))


def mesh_match(ob, geo, tol=REBUILD_TOL):
    """Builder geometry vs saved mesh: same vertex / face counts and every vertex within tol both ways."""
    vs, ps = S3.mesh_world(ob, evaluated=False)
    npoly = len(ob.data.polygons)              # mesh_world returns triangles; compare the stored polygons
    if len(vs) != len(geo.v) or npoly != len(geo.f):
        return False, f"{len(vs)}/{npoly} vs {len(geo.v)}/{len(geo.f)} vertices/faces"
    kd = KDTree(len(vs))
    for i, v in enumerate(vs):
        kd.insert(Vector(v), i)
    kd.balance()
    kg = KDTree(len(geo.v))
    for i, v in enumerate(geo.v):
        kg.insert(Vector(v), i)
    kg.balance()
    w = max(max(kd.find(Vector(v))[2] for v in geo.v), max(kg.find(Vector(v))[2] for v in vs))
    return w <= tol, round(w, 7)


def derive_trapeze(ob, rec):
    """Parameters of a Stage 3 trapeze from its saved mesh: rods (2), channel, nuts (2), saddles; rebuilt with
    S3.trapeze and compared with the mesh."""
    cs = S32.components(ob)
    rods = sorted([c for c in cs if c[1] == 0 and (c[3].z - c[2].z) > 0.1], key=lambda c: (c[2].x + c[2].y))
    ch = [c for c in cs if c[1] == 0 and (c[3].z - c[2].z) <= 0.1]
    sad = [c for c in cs if c[1] == 1 and (c[3].z - c[2].z) < 0.0065]
    nuts = [c for c in cs if c[1] == 1 and (c[3].z - c[2].z) >= 0.0065]
    if len(rods) != 2 or len(ch) != 1 or len(nuts) != 2 or not sad:
        raise RuntimeError(f"{rec['id']}: unexpected trapeze components ({len(rods)} rods, {len(ch)} channels, "
                           f"{len(nuts)} nuts, {len(sad)} saddles)")
    p0, p1 = Vector(rec["path"][0]), Vector(rec["path"][-1])
    rp = [Vector(((c[2].x + c[3].x) / 2, (c[2].y + c[3].y) / 2, 0.0)) for c in rods]
    if (rp[1] - rp[0]).dot(p1 - p0) < 0:
        rp.reverse()
        rods.reverse()
    n = (rp[1] - rp[0]).normalized()
    half = (rp[1] - rp[0]).length / 2
    c = (rp[0] + rp[1]) / 2
    t = vec2(rec["data"]["line_t"]).normalized()
    if abs(t.dot(n)) > 1e-6:
        raise RuntimeError(f"{rec['id']}: rod line not perpendicular to the bundle")
    z_lane = p0.z
    zc = (ch[0][2].z + ch[0][3].z) / 2
    r_max = z_lane - zc - 0.005 - 0.0205
    lanes = sorted([((Vector(((s[2].x + s[3].x) / 2, (s[2].y + s[3].y) / 2, 0)) - c).dot(n), z_lane - s[3].z)
                    for s in sad])
    tops = {0: rods[0][3].z, 1: rods[1][3].z}

    def ztop(p, c=c, n=n, tops=tops):
        return tops[0] if (Vector((p.x, p.y, 0)) - c).dot(n) < 0 else tops[1]
    g = S3.Geo()
    S3.trapeze(g, Vector((c.x, c.y, z_lane)), t, n, half, z_lane, r_max, lanes, ztop)
    ok, dev = mesh_match(ob, g)
    return {"id": rec["id"], "c": Vector((c.x, c.y, z_lane)), "t": t, "n": n, "half": half, "z": z_lane, "zc": zc,
            "r": r_max, "lanes": lanes, "tops": [tops[0], tops[1]], "rods": [Vector((p.x, p.y, 0)) for p in rp],
            "rebuild_ok": ok, "rebuild_dev": dev}


def derive_stand(ob, rec):
    """Parameters of a Stage 3 single-post roof stand from its saved mesh (post, arm, base plate); rebuilt with
    S3.post_stand and compared with the mesh."""
    cs = S32.components(ob)
    plate = [c for c in cs if c[1] == 1]
    st = sorted([c for c in cs if c[1] == 0], key=lambda c: c[3].z - c[2].z)
    if len(plate) != 1 or len(st) != 2:
        raise RuntimeError(f"{rec['id']}: unexpected stand components")
    arm, post = st
    t = vec2(rec["data"]["line_t"]).normalized()
    n = Vector((-t.y, t.x, 0.0))
    side = int(rec["data"]["side"])
    p = Vector(((plate[0][2].x + plate[0][3].x) / 2, (plate[0][2].y + plate[0][3].y) / 2, 0.0))
    base_z = plate[0][2].z
    za = (arm[2].z + arm[3].z) / 2
    ext = arm[3] - arm[2]
    L_arm = abs(ext.x * n.x) + abs(ext.y * n.y)
    r = (L_arm - 0.12) / 1.5
    off = side * (r + 0.08)
    c = p - n * off
    z_lane = za + r + 0.005 + 0.0205
    c = Vector((c.x, c.y, z_lane))
    g = S3.Geo()
    S3.post_stand(g, c, t, n, side, z_lane, r, base_z=base_z)
    ok, dev = mesh_match(ob, g)
    return {"id": rec["id"], "c": c, "t": t, "n": n, "side": side, "r": r, "z": z_lane, "base_z": base_z,
            "rebuild_ok": ok, "rebuild_dev": dev}


def stand_builder(P, c, side):
    def build(geo, P=P, c=c, side=side):
        S3.post_stand(geo, c, P["t"], P["n"], side, P["z"], P["r"], base_z=P["base_z"])
    return build


def two_tier_builder(T):
    """Two-tier trapeze: Stage 3 trapeze (lower tier, rods to the soffit) + upper 41x41 channel on the same rods,
    nut under the upper channel on each rod (same nut as the lower tier), saddles of the upper lanes."""
    def build(geo, T=T):
        c, t, n, half = T["c"], T["t"], T["n"], T["half"]
        S3.trapeze(geo, c, t, n, half, T["zA"], T["rA"], T["lanesA"], T["ztop"])
        zcB = T["zB"] - T["rB"] - 0.005 - 0.0205
        geo.obox(Vector((c.x, c.y, zcB)), n, t, half + 0.035, 0.0205, 0.0205, mat=0)
        for sgn in (-1, 1):
            p = c + n * (sgn * half)
            geo.cyl(Vector((p.x, p.y, zcB - 0.035)), Vector((p.x, p.y, zcB - 0.02)), 0.009, seg=6, mat=1)
        for po, rl in T["lanesB"]:
            q = c + n * po
            geo.obox(Vector((q.x, q.y, T["zB"] - rl - 0.0025)), t, n, 0.05, rl * 0.7, 0.0025, mat=1)
    return build


def bodies(build):
    """Stage 3 H3 bodies (hard Geo(0, 0.004), envelope Geo(0.025, 0.03)) and the exact mesh (as saved) with its
    0.2 mm inset body."""
    a = S3.Geo(0.0, 0.004)
    build(a)
    e = S3.Geo(CLEARANCE, 0.03)
    build(e)
    x = S3.Geo()
    build(x)
    Vx = [Vector(v) for v in x.v]
    S = S32.shrink(Vx, [list(f) for f in x.f], INSET)
    return {"bb": S3.bbox_of(a.v), "bvh": BVHTree.FromPolygons(a.v, a.f), "verts": a.v,
            "ebb": S3.bbox_of(e.v), "ebvh": BVHTree.FromPolygons(e.v, e.f),
            "xbb": S3.bbox_of(x.v), "xbvh": BVHTree.FromPolygons(x.v, x.f),
            "sbb": S3.bbox_of(S), "sbvh": BVHTree.FromPolygons(S, x.f), "geo": x}


def mesh_volume(geo):
    vol = 0.0
    for f in geo.f:
        a = Vector(geo.v[f[0]])
        for k in range(1, len(f) - 1):
            b, c = Vector(geo.v[f[k]]), Vector(geo.v[f[k + 1]])
            vol += a.dot(b.cross(c)) / 6.0
    return abs(vol)


def check_support(B, obs, hyd, rec_by_obj, carried, ignore, extra=()):
    """One new support: Stage 3 H3 (hard / containment / soft) vs structure + ductwork and vs hydronic elements
    (a support is not a clash with the runs it carries; supports / packer sets -> H11), exact mesh 0.2 mm inset vs
    everything (incl. carried pipes, packers, reserved zones), H11 vs every other support / packer set and the
    25 mm support-to-support target."""
    R = OrderedDict(h3_structure_hvac=[], h3_hydronic_hard=[], h3_hydronic_soft=[], inset_hard=[], h11=[],
                    support_clearance=[])
    inside = S3.Validator.inside
    n = 0
    for name, kind, obb, obvh, cat in obs.query(B["ebb"]):
        n += 1
        if S3.aabb_hit(B["bb"], obb) and B["bvh"].overlap(obvh):
            R["h3_structure_hvac"].append(f"HARD {name} ({kind})")
        elif S3.aabb_hit(B["bb"], obb) and inside(obvh, Vector(B["verts"][0])) and \
                inside(obvh, Vector(B["verts"][len(B["verts"]) // 2])):
            R["h3_structure_hvac"].append(f"CONTAINED {name} ({kind})")
        elif B["ebvh"].overlap(obvh):
            R["h3_structure_hvac"].append(f"SOFT {name} ({kind})")
    for name, kind, obb, obvh, cat in obs.query(B["sbb"]):
        if B["sbvh"].overlap(obvh):
            R["inset_hard"].append(f"{name} ({kind})")
    for i in hyd.query(B["ebb"]):
        ob = hyd.objs[i]
        name = ob.name
        if name in ignore:
            continue
        n += 1
        rec = rec_by_obj.get(name)
        cls = rec["class"] if rec else "?"
        hb, obb = hyd.bvh(i), hyd.bb[i]
        if cls in ("Pipe Support", "Support Packer Set"):
            if S3.aabb_hit(B["xbb"], obb) and B["xbvh"].overlap(hb):
                R["h11"].append(f"{rec['id']} ({cls})")
            elif B["ebvh"].overlap(hb):
                R["support_clearance"].append(f"{rec['id']} ({cls})")
            continue
        if S3.aabb_hit(B["sbb"], obb) and B["sbvh"].overlap(hb):
            R["inset_hard"].append(f"{rec['id'] if rec else name} ({cls})")
        if cls == "Coordination Zone":
            continue
        if rec and S3.run_of(rec.get("key") or "") in carried:
            continue
        if S3.aabb_hit(B["bb"], obb) and B["bvh"].overlap(hb):
            R["h3_hydronic_hard"].append(f"{rec['id'] if rec else name} ({cls})")
        elif B["ebvh"].overlap(hb):
            R["h3_hydronic_soft"].append(f"{rec['id'] if rec else name} ({cls})")
    for nb in extra:
        n += 1
        if S3.aabb_hit(B["xbb"], nb["B"]["xbb"]) and B["xbvh"].overlap(nb["B"]["xbvh"]):
            R["h11"].append(f"{nb['id']} (new support)")
        elif B["ebvh"].overlap(nb["B"]["xbvh"]) or nb["B"]["ebvh"].overlap(B["xbvh"]):
            R["support_clearance"].append(f"{nb['id']} (new support)")
    R["pairs_tested"] = n
    R["ok"] = not any(R[k] for k in ("h3_structure_hvac", "h3_hydronic_hard", "h3_hydronic_soft", "inset_hard", "h11",
                                     "support_clearance"))
    return R


# =============================================================================
# 5. RUN GEOMETRY AND STRICT H7 (record based)
# =============================================================================
def poly_of(es):
    es = sorted(es, key=lambda e: e["draw_order"])
    V = []
    for e in es:
        for p in e["path"]:
            if not V or math.dist(V[-1], p) > 1e-6:
                V.append(list(p))
    W = [V[0]]
    for k in range(1, len(V) - 1):
        a, b, c = W[-1], V[k], V[k + 1]
        u = [b[i] - a[i] for i in range(3)]
        w = [c[i] - b[i] for i in range(3)]
        cr = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
        if math.sqrt(sum(x * x for x in cr)) > 1e-9 * (1 + math.hypot(*u) * math.hypot(*w)) or \
                sum(u[i] * w[i] for i in range(3)) < 0:
            W.append(b)
    W.append(V[-1])
    cum = [0.0]
    for a, b in zip(W, W[1:]):
        cum.append(cum[-1] + math.dist(a, b))
    return W, cum


def project(V, cum, p):
    best = (9e9, 0.0)
    for k in range(len(V) - 1):
        a, b = V[k], V[k + 1]
        d = [b[i] - a[i] for i in range(3)]
        L2 = sum(x * x for x in d)
        if L2 < 1e-12:
            continue
        t = max(0.0, min(1.0, sum((p[i] - a[i]) * d[i] for i in range(3)) / L2))
        q = [a[i] + d[i] * t for i in range(3)]
        dist = math.dist(q, p)
        if dist < best[0]:
            best = (dist, cum[k] + t * math.sqrt(L2))
    return best[1]


def point_at(V, cum, s):
    for k in range(len(V) - 1):
        if s <= cum[k + 1] + 1e-9:
            ln = cum[k + 1] - cum[k]
            t = (s - cum[k]) / ln if ln > 1e-9 else 0
            return [V[k][i] + (V[k + 1][i] - V[k][i]) * t for i in range(3)]
    return list(V[-1])


def support_point(e):
    d = e.get("data") or {}
    p = e["path"]
    if e["type"] == POST_STAND:
        return list(p[0])
    if "line_o" in d and "along_m" in d:
        return [d["line_o"][0] + d["line_t"][0] * d["along_m"], d["line_o"][1] + d["line_t"][1] * d["along_m"], p[0][2]]
    return [(p[0][i] + p[-1][i]) / 2 for i in range(3)]


def bundles_of(e):
    d = e.get("data") or {}
    out = list(d.get("bundles") or ([d["bundle"]] if d.get("bundle") else []))
    if "|SUP|X|" in (e.get("key") or "") and d.get("bundle"):
        p = d["bundle"].split("|")
        if len(p) == 3 and p[2] == "E":
            out.append("|".join(p[:2] + ["W"]))
    return out


class RunGeo:
    def __init__(self, elements):
        self.runs = defaultdict(list)
        for e in elements:
            if e["system"] == "HSUP":
                continue
            if e["class"] in RUN_CLASSES or e["plan_symbol"] in RUN_SYMBOLS:
                self.runs[S3.run_of(e["key"])].append(e)
        self._p = {}

    def poly(self, rk):
        if rk not in self._p:
            self._p[rk] = poly_of(self.runs[rk])
        return self._p[rk]

    def runs_of_bundle(self, b):
        if b in self.runs:
            return [b]
        return sorted(rk for rk in self.runs if rk.startswith(b + "|"))


class SpanCheck:
    """Strict H7 on record geometry (support points: support records with their bundles; Stage 3.1 beam-mounted
    hangers by their exact lane points)."""

    def __init__(self, rg, supports, hangers):
        self.rg = rg
        self.by_b = defaultdict(list)
        for e in supports:
            if "|SUP|BM|" in (e.get("key") or ""):
                continue
            for b in bundles_of(e):
                self.by_b[b].append((e["id"], support_point(e)))
        self.lanes = defaultdict(list)
        for h in hangers:
            for ln in h["lanes"]:
                self.lanes[ln["run"]].append((h["id"], ln["q"]))

    def pts_of(self, rk):
        if rk in self.by_b:
            return list(self.by_b[rk])
        return list(self.by_b.get("|".join(rk.split("|")[:3]), []))

    def spans(self, rk, remove=(), add=()):
        V, cum = self.rg.poly(rk)
        L = cum[-1]
        ss = []
        pts = [(sid, p) for sid, p in self.pts_of(rk) if sid not in remove] + list(add)
        for sid, p in pts:
            s = project(V, cum, p)
            q = point_at(V, cum, s)
            if math.hypot(q[0] - p[0], q[1] - p[1]) < 1.0 and abs(q[2] - p[2]) < 0.5:
                ss.append((round(s, 4), sid))
        for sid, q in self.lanes.get(rk, []):
            if sid in remove:
                continue
            s = project(V, cum, q)
            if math.dist(point_at(V, cum, s), q) < 0.005:
                ss.append((round(s, 4), sid))
        fixed = [(0.0, "start"), (round(L, 4), "end")]
        for k in range(len(V) - 1):
            if abs(V[k + 1][2] - V[k][2]) > 1e-3:
                fixed += [(round(cum[k], 4), "vert"), (round(cum[k + 1], 4), "vert")]
        allp = sorted(set(ss + fixed))
        pipes = [e for e in sorted(self.rg.runs[rk], key=lambda e: e["draw_order"]) if e["class"] == "Pipe"]
        ext = [(min(project(V, cum, e["path"][0]), project(V, cum, e["path"][-1])),
                max(project(V, cum, e["path"][0]), project(V, cum, e["path"][-1])), e) for e in pipes]
        dns = {}
        for e in pipes:
            if "section" in (e.get("data") or {}):
                dns.setdefault(e["data"]["section"], e["dn"])
        res = []
        for (a, ia), (b, ib) in zip(allp, allp[1:]):
            if b - a < 1e-9:
                continue
            mid = (a + b) / 2
            if self.is_vert(V, cum, mid):
                continue
            best = next((e for s0, s1, e in ext if s0 - 1e-6 <= mid <= s1 + 1e-6), None)
            if best is None:
                dn = min(e["dn"] for e in pipes)
            else:
                k = best["data"].get("section", 0)
                dn = min([dns.get(k - 1, best["dn"]) if k > 0 else best["dn"], dns.get(k, best["dn"])])
            res.append({"run": rk, "a": a, "b": b, "L": round(b - a, 4), "limit": S3.support_spacing(dn), "dn": dn,
                        "from": ia, "to": ib, "point": [round(c, 3) for c in point_at(V, cum, mid)]})
        return res

    @staticmethod
    def is_vert(V, cum, s):
        for k in range(len(V) - 1):
            if cum[k] - 1e-9 <= s <= cum[k + 1] + 1e-9:
                return abs(V[k + 1][2] - V[k][2]) > 1e-3
        return False

    def check(self, runs, remove=(), add_by_run=None):
        out = {"runs": len(runs), "spans": 0, "violations": [], "worst": None}
        worst = (0.0, None)
        for rk in runs:
            for sp in self.spans(rk, remove, (add_by_run or {}).get(rk, ())):
                out["spans"] += 1
                r = sp["L"] / sp["limit"]
                if r > worst[0]:
                    worst = (r, sp)
                if sp["L"] > sp["limit"] + 1e-9:
                    out["violations"].append(sp)
        if worst[1]:
            w = worst[1]
            out["worst"] = OrderedDict(ratio=round(worst[0], 3), run=w["run"], span_m=w["L"], limit_m=w["limit"],
                                       between=[w["from"], w["to"]])
        return out


# =============================================================================
# 6. DETAIL CAMERA, LOCAL RENDERS (never rendered while building)
# =============================================================================
def add_camera33(C, name, loc, target, lens):
    cam = bpy.data.cameras.new(name)
    cam.lens, cam.sensor_width, cam.clip_start, cam.clip_end = lens, 36.0, 0.02, 900.0
    ob = bpy.data.objects.new(name, cam)
    ob.location = Vector(loc)
    ob.rotation_euler = (Vector(target) - ob.location).to_track_quat("-Z", "Y").to_euler()
    ob["HBC_Stage"] = STAGE
    C["VIEW"].objects.link(ob)
    return ob


def detail_camera33(site, C, obs, hyd, cands):
    """Close-up of a Stage 3.3 two-tier trapeze on L03 (both channels, rods, nuts, saddles and packers in frame and
    not hidden by structure, ductwork or other hydronic elements)."""
    L3 = site.lv(2)
    scene = bpy.context.scene
    tried = []
    for it in cands:
        T = it["T"]
        c, t, n, half = T["c"], T["t"], T["n"], T["half"]
        zcA = T["zA"] - T["rA"] - 0.0255
        zcB = T["zB"] - T["rB"] - 0.0255
        pts = [Vector((p.x, p.y, z)) for p in (c - n * half, c + n * half, c) for z in (zcA, zcB)]
        tgt = Vector((c.x, c.y, (zcA + zcB) / 2))
        own = set(it["own"])
        for along, side, dz, lens in ((1.6, 0.6, -0.30, 35.0), (-1.6, 0.6, -0.30, 35.0), (1.6, -0.6, -0.30, 35.0),
                                      (-1.6, -0.6, -0.30, 35.0), (1.3, 1.0, -0.45, 28.0), (-1.3, 1.0, -0.45, 28.0),
                                      (1.3, -1.0, -0.45, 28.0), (-1.3, -1.0, -0.45, 28.0), (2.2, 0.4, -0.20, 50.0),
                                      (-2.2, 0.4, -0.20, 50.0)):
            loc = tgt + t * along + n * side + Vector((0, 0, dz))
            if loc.z < L3["z"] + 0.3:
                continue
            cam = add_camera33(C, "CAM_HYD_S33_tmp", loc, tgt, lens)
            bpy.context.view_layer.update()
            ok_f = ok_l = 0
            for p in pts:
                v = world_to_camera_view(scene, cam, p)
                if 0.06 <= v.x <= 0.94 and 0.06 <= v.y <= 0.94 and v.z > 0:
                    ok_f += 1
                d = p - loc
                dist = d.length
                bb = [min(loc.x, p.x), min(loc.y, p.y), min(loc.z, p.z), max(loc.x, p.x), max(loc.y, p.y),
                      max(loc.z, p.z)]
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
                ok_l += 0 if blocked else 1
            cd = cam.data
            bpy.data.objects.remove(cam)
            bpy.data.cameras.remove(cd)
            tried.append({"support": it["id"], "location": S3.rnd(loc), "lens": lens, "in_frame": ok_f,
                          "line_of_sight": ok_l, "points": len(pts)})
            if ok_f == len(pts) and ok_l == len(pts):
                ob = add_camera33(C, f"CAM_HYD_S33_{L3['code']}_TwoTierTrapeze_{it['id']}", loc, tgt, lens)
                ob["HYD_view"] = f"s33_twotier_{L3['code']}"
                ob["HYD_view_mode"] = "interior"
                ob["HYD_render_file"] = f"HBC_S33_10_{L3['code']}_TwoTierTrapeze_Detail.png"
                ob["HYD_target"] = json.dumps(S3.rnd(tgt))
                return ob, {"camera": ob.name, "support": it["id"], "target": S3.rnd(tgt), "tried": tried}
    return None, {"note": "no unobstructed camera position found", "tried": tried}


RENDER_JOBS33 = [("10_L03_TwoTierTrapeze_Detail", "s33_twotier_L03", "interior")]


def collect_cams33():
    cams = {}
    for cn in (S3.COLL["VIEW"], S31.COLL31["VIEW"], S32.COLL32["VIEW"], COLL33["VIEW"]):
        c = bpy.data.collections.get(cn)
        for ob in (c.objects if c else []):
            if ob.type == "CAMERA" and "HYD_view" in ob:
                cams[ob["HYD_view"]] = ob
    return cams


def render_views33(site, cams, out_dir, samples=None, res=None, only=None, dry=False):
    """Stage 3.2 render set + the Stage 3.3 two-tier detail; every issue marker and the superseded REV7 supports
    hidden; single-floor views isolate L03 incl. its hangers, packers and Stage 3.3 supports. Visibility changes
    are temporary (Stage 3 ViewState) and restored."""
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
    markers = S32.marker_collections_all() + [n for n in marker_collections33() if bpy.data.collections.get(n)]
    occ = [site.code(i) for i in site.occ]
    hang = {code: S31.HANGER_COLL.format(code=code) for code in occ}
    lvl_colls = sorted(c.name for c in bpy.data.collections if re.match(S32.PACKER_RE, c.name) or
                       re.match(SUP_RE, c.name) or re.match(PK_RE, c.name))
    L3 = site.lv(2)
    keep_l3 = {S32.PACKER_COLL.format(code=L3["code"]), SUP_COLL.format(code=L3["code"]),
               PK_COLL.format(code=L3["code"])}
    files, report = [], []
    vs = S3.ViewState()
    for fname, ck, mode in list(S3.RENDER_JOBS) + list(S31.RENDER_JOBS31) + list(S32.RENDER_JOBS32) + RENDER_JOBS33:
        if only and ck not in only and fname not in only:
            continue
        if ck not in cams:
            log(f"view {ck} has no camera - skipped")
            continue
        for c in S3.EXCLUDED_COLLS:
            vs.exclude(S3.COLL[c], True)
        for c in markers:
            vs.exclude(c, True)
        vs.exclude(COLL33["SUPERSEDED"], True)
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
            for c in lvl_colls:
                vs.exclude(c, c not in keep_l3)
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
        sup_names = {ob.name for ob in bpy.data.collections[COLL33["SUPERSEDED"]].objects} \
            if bpy.data.collections.get(COLL33["SUPERSEDED"]) else set()
        n_mk = sum(1 for ob in vis if "HYD_marker" in ob.keys()
                   or ob.name.startswith(("HYD_ISSUE_", "HYD_S31_ISSUE_", "HYD_S32_ISSUE_", "HYD_S33_ISSUE_")))
        n_sup = sum(1 for ob in vis if ob.name in sup_names)
        n33 = sum(1 for ob in vis if is33(ob.get("HBC_Stage")))
        report.append({"view": ck, "file": f"HBC_S33_{fname}.png", "mode": mode, "visible_mesh_objects": len(vis),
                       "visible_markers": n_mk, "visible_superseded": n_sup, "visible_stage3_3_objects": n33})
        if not dry:
            sc.camera = cams[ck]
            path = os.path.join(out_dir, f"HBC_S33_{fname}.png")
            rs.filepath = path
            t0 = time.time()
            bpy.ops.render.render(write_still=True)
            files.append(path)
            log(f"render {fname} ({time.time() - t0:.1f} s)")
        else:
            log(f"dry run {ck}: {len(vis)} visible meshes, {n_mk} markers, {n_sup} superseded, {n33} Stage 3.3 objects")
        vs.restore()
    (sc.camera, rs.resolution_x, rs.resolution_y, rs.resolution_percentage, rs.filepath,
     rs.image_settings.file_format, sc.eevee.taa_render_samples) = saved
    return files, report


def render_only33(a):
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    load_modules(a)
    if bpy.data.collections.get(COLL33["ROOT"]) is None:
        raise RuntimeError("no Stage 3.3 model found - open HORIZON_BC_STAGE_03_3.blend or pass --in")
    site = S3.Site()
    base = os.path.dirname(bpy.data.filepath) or os.getcwd()
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base, REPORT_DIR)
    files, rep = render_views33(site, collect_cams33(), os.path.join(rep_dir, "renders"), a["samples"], a["res"],
                                a["views"], dry=a["dry_run"])
    log(f"{len(files)} renders written to {os.path.join(rep_dir, 'renders')}" if not a["dry_run"]
        else f"dry run: {len(rep)} views checked, nothing rendered")
    return rep


# =============================================================================
# 7. ARGUMENTS
# =============================================================================
def parse_args(argv):
    a = {"in": None, "out": None, "reports": None, "s3": None, "s31": None, "s32": None, "render_only": False,
         "samples": None, "res": None, "views": None, "dry_run": False}
    if argv is None:
        argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    i = 0
    while i < len(argv):
        k = argv[i]
        if k in ("--in", "--out", "--reports", "--s3", "--s31", "--s32", "--samples", "--res", "--views") and \
                i + 1 < len(argv):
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
        i += 1
    return a


# =============================================================================
# 8. MAIN
# =============================================================================
def main(argv=None):
    t_start = time.time()
    a = parse_args(argv)
    if a["render_only"]:
        return render_only33(a)
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    mods = load_modules(a)
    sc = bpy.context.scene
    T32 = S32.TXT32
    rolled = rollback33()
    bpy.context.view_layer.update()
    stage_now = sc.get("HBC_Stage")
    if any(t not in bpy.data.texts for t in T32.values()) or bpy.data.collections.get(S32.COLL32["ROOT"]) is None \
            or not is32(stage_now):
        raise RuntimeError(f"Stage 3.2 model not found (scene HBC_Stage = {stage_now}): open HORIZON_BC_STAGE_03_2.blend "
                           "(or a Stage 3.3 file) or pass --in")
    log(f"Stage 3.3 start ({'previous Stage 3.3 run rolled back' if rolled else 'fresh'}); Blender "
        f"{bpy.app.version_string}; Stage 3.2 script {mods['p32']}")
    before = snapshot33()
    baseline = S31.snapshot_digest(before)
    log(f"baseline snapshot: {before['counts']} ({before['seconds']} s), digest {baseline[:16]}")
    meta32 = json.loads(bpy.data.texts[T32["elements"]].as_string(), object_pairs_hook=OrderedDict)
    J32 = json.loads(bpy.data.texts[T32["corrections"]].as_string(), object_pairs_hook=OrderedDict)
    Q32 = json.loads(bpy.data.texts[T32["quantities"]].as_string(), object_pairs_hook=OrderedDict)
    s32_report = bpy.data.texts[T32["report"]].as_string()
    E32 = meta32["elements"]
    total32 = len(E32)
    if sc.get("HBC_S32_Elements") != total32:
        raise RuntimeError("Stage 3.2 element text does not match the scene record count")
    rec_digest0 = records_digest(E32)
    reg_digest0 = hashlib.sha1(json.dumps([J32["findings"], J32["issues"], J32["actions"]]).encode()).hexdigest()
    E = {e["id"]: e for e in E32}
    rec_by_obj = {e["object"]: e for e in E32 if e.get("object")}
    pkset_of = {e["parent"]: e for e in E32 if e["class"] == "Support Packer Set"}
    M = S31.material_lookup()
    galv = bpy.data.materials.get("HYD_Support_Galvanised")
    if galv is None:
        raise RuntimeError("material HYD_Support_Galvanised not found")
    site = S3.Site()
    obj = lambda sid: bpy.data.objects[E[sid]["object"]]

    # ------------------------------------------------------------------ REV7: the 35 pairs (scoped re-check)
    so = J32["stage3_2"]["support_overlap"]
    pairs = [OrderedDict(p) for p in so["detail"]]
    obs32 = OrderedDict((o["id"], o) for o in J32["observations"] if o["id"] in ("S32-OBS-001", "S32-OBS-002"))
    if len(obs32) != 2:
        raise RuntimeError("observations S32-OBS-001 / S32-OBS-002 not found in the Stage 3.2 register")
    mesh_bvh = {}

    def sbvh(sid):
        if sid not in mesh_bvh:
            vs, ps = S3.mesh_world(obj(sid), evaluated=False)
            mesh_bvh[sid] = (S3.bbox_of(vs), BVHTree.FromPolygons(vs, ps))
        return mesh_bvh[sid]

    def overlap(sa, sb):
        ba, va = sbvh(sa)
        bb_, vb = sbvh(sb)
        return S3.aabb_hit(ba, bb_, 0.0) and bool(va.overlap(vb))
    rev7_pairs = [overlap(p["a"], p["b"]) for p in pairs]
    log(f"REV7: {len(pairs)} recorded support pairs (S32-OBS-001 {len(obs32['S32-OBS-001']['pairs'])}, S32-OBS-002 "
        f"{len(obs32['S32-OBS-002']['pairs'])}); intersecting on the saved meshes: {sum(rev7_pairs)}")
    if not all(rev7_pairs) or len(pairs) != len(obs32["S32-OBS-001"]["pairs"]) + len(obs32["S32-OBS-002"]["pairs"]):
        raise RuntimeError("the recorded Stage 3.2 support pairs are not reproduced on the saved meshes")

    # ------------------------------------------------------------------ H7 method proof (REV5 strict findings)
    rg = RunGeo(E32)
    hangers31 = J32["stage3_1"]["hangers"]
    sup_recs = [e for e in E32 if e["class"] == "Pipe Support"]
    t1 = time.time()
    sp5 = SpanCheck(rg, [e for e in sup_recs if e["rev"] != "REV6"], [])
    found5 = []
    for rk in sorted(rg.runs):
        if rk.endswith("|EV") or "|MAIN" in rk:
            continue
        found5 += [sp for sp in sp5.spans(rk) if sp["L"] > sp["limit"] + 1e-9]
    ref5 = J32["stage3_1"]["rev5_strict_findings"]
    unmatched = list(found5)
    matched = 0
    for f in ref5:
        best = None
        for sp in unmatched:
            if abs(sp["L"] - f["measured"]) < 0.0015 and max(abs(a_ - b_) for a_, b_ in zip(sp["point"], f["point"])) < 0.02:
                best = sp
                break
        if best is not None:
            unmatched.remove(best)
            matched += 1
    h7_proof = OrderedDict(stage3_1_rev5_strict_findings=len(ref5), found=len(found5), matched=matched,
                           extra=len(unmatched), reproduced=matched == len(ref5) and not unmatched,
                           seconds=round(time.time() - t1, 1))
    log(f"H7 method proof: REV5 strict findings {len(ref5)}, found {len(found5)}, matched {matched} "
        f"({h7_proof['seconds']} s)")
    if not h7_proof["reproduced"]:
        raise RuntimeError("the record-based strict H7 does not reproduce the Stage 3.1 REV5 findings")
    spans7 = SpanCheck(rg, sup_recs, hangers31)

    # ------------------------------------------------------------------ classification of the 35 pairs
    for p in pairs:
        ta, tb = E[p["a"]]["type"], E[p["b"]]["type"]
        if p["duplicate"]:
            p["cat"] = "duplicate"
        elif ta == TRAPEZE and tb == TRAPEZE:
            p["cat"] = "trapeze"
        else:
            p["cat"] = "roof"
    retire = OrderedDict()                     # support id -> reason
    redesign = []                              # unchanged supports whose packer set is replaced
    actions_plan = []
    for p in pairs:
        if p["cat"] == "duplicate":
            keep, drop = sorted((p["a"], p["b"]))
            retire[drop] = "duplicate"
            redesign.append(keep)
            actions_plan.append({"kind": "remove_duplicate", "pairs": [p], "retire": [drop], "keep": keep})
    for p in pairs:
        if p["cat"] != "roof" or (p["a"] in retire or p["b"] in retire):
            continue
        ea, eb = E[p["a"]], E[p["b"]]
        da, db = ea.get("data") or {}, eb.get("data") or {}
        if ea["type"] == POST_STAND and eb["type"] == POST_STAND and da.get("bundle") == db.get("bundle") and \
                da.get("segment") == db.get("segment") and da.get("side") == db.get("side") and \
                abs(da["along_m"] - db["along_m"]) <= MERGE_MAX:
            keep, drop = sorted((p["a"], p["b"]))
            retire[drop] = "merged"
            actions_plan.append({"kind": "merge", "pairs": [p], "retire": [drop], "keep": keep})
    for p in pairs:                            # pairs closed by removing a duplicate
        if p["cat"] == "roof" and not p["duplicate"] and (p["a"] in retire or p["b"] in retire) and \
                not any(p in ap["pairs"] for ap in actions_plan):
            r = p["a"] if p["a"] in retire else p["b"]
            ap = next(ap for ap in actions_plan if r in ap["retire"])
            ap["pairs"].append(p)
    move_pairs = [p for p in pairs if p["cat"] == "roof" and not any(p in ap["pairs"] for ap in actions_plan)]
    tt_pairs = [p for p in pairs if p["cat"] == "trapeze"]
    log(f"plan: {sum(1 for p in pairs if p['cat'] == 'duplicate')} duplicate pairs, {len(tt_pairs)} coinciding "
        f"trapeze pairs -> two-tier, {sum(1 for ap in actions_plan if ap['kind'] == 'merge')} merged stand pairs, "
        f"{len(move_pairs)} roof pairs to separate by a stand move, "
        f"{sum(len(ap['pairs']) for ap in actions_plan) - sum(1 for ap in actions_plan)} pair(s) closed by a removal")

    # ------------------------------------------------------------------ obstacles and active hydronic objects
    extra_skip = {S32.COLL32[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED", "VIEW")} | set(COLL33.values())
    obs = S3.Obstacles()
    n1, nh = obs.build()
    hyd0 = S32.HydIndex(S32.hydronic_objects(extra_skip))
    log(f"obstacles: {n1} Stage 1 objects, {nh} active HVAC objects, {len(hyd0.objs)} active hydronic objects")
    ignore_base = set()
    for sid in retire:
        ignore_base.add(E[sid]["object"])
        if sid in pkset_of:
            ignore_base.add(pkset_of[sid]["object"])
    for sid in redesign:
        if sid in pkset_of:
            ignore_base.add(pkset_of[sid]["object"])
    accepted = []                              # new supports accepted so far: {"id", "B", ...}
    h7_rm = set(retire)                        # supports already retired / replaced (H7 of later candidates)
    h7_add = defaultdict(list)                 # run -> [(id, point)] of new supports already accepted

    def h7_try(runs, rm, add):
        a2 = defaultdict(list)
        for rk in runs:
            a2[rk] = list(h7_add.get(rk, [])) + [pt for r_, pt in add if r_ == rk]
        return spans7.check(runs, remove=h7_rm | set(rm), add_by_run=a2)

    # ------------------------------------------------------------------ two-tier trapezes (24)
    t1 = time.time()
    two_tiers = []
    for p in tt_pairs:
        pa, pb = derive_trapeze(obj(p["a"]), E[p["a"]]), derive_trapeze(obj(p["b"]), E[p["b"]])
        lo_, up_ = (pa, pb) if pa["z"] < pb["z"] else (pb, pa)
        bE, bW = E[lo_["id"]]["data"]["bundle"], E[up_["id"]]["data"]["bundle"]
        if not (lo_["rebuild_ok"] and up_["rebuild_ok"]):
            raise RuntimeError(f"Stage 3 trapeze rebuild differs from the saved mesh: {lo_['id']} {lo_['rebuild_dev']}, "
                               f"{up_['id']} {up_['rebuild_dev']}")
        if abs(lo_["t"].dot(up_["t"]) - 1.0) > 1e-9 or abs((up_["c"] - lo_["c"]).dot(lo_["n"])) > 0.002 or \
                abs(up_["half"] - lo_["half"]) > 0.002:
            raise RuntimeError(f"{lo_['id']} / {up_['id']}: trapezes not on one rod line")
        dt_up = (up_["c"] - lo_["c"]).dot(lo_["t"])
        runs_t = rg.runs_of_bundle(bE) + rg.runs_of_bundle(bW)
        carried = set(runs_t)
        ignore = ignore_base | {E[lo_["id"]]["object"], E[up_["id"]]["object"]}
        tried, chosen = [], None
        for lab, dt in (("lower tier position", 0.0), ("upper tier position", dt_up), ("mid position", dt_up / 2)):
            if any(abs(dt - x["shift_m"]) < 1e-9 for x in tried):
                continue
            c = lo_["c"] + lo_["t"] * dt
            n, t, half = lo_["n"], lo_["t"], lo_["half"]
            rods = [c - n * half, c + n * half]
            tops = [obs.soffit(r.x, r.y, lo_["z"] + 0.05, lo_["z"] + 4.05) for r in rods]

            def ztop(q, c=c, n=n, tops=tops):
                return tops[0] if (Vector((q.x, q.y, c.z)) - c).dot(n) < 0 else tops[1]
            lanesB = [(po + (up_["c"] - c).dot(n), rl) for po, rl in up_["lanes"]]
            T = OrderedDict(c=c, t=t, n=n, half=half, zA=lo_["z"], rA=lo_["r"], lanesA=lo_["lanes"], zB=up_["z"],
                            rB=up_["r"], lanesB=lanesB, ztop=ztop, tops=tops)
            B = bodies(two_tier_builder(T))
            R = check_support(B, obs, hyd0, rec_by_obj, carried, ignore, accepted)
            pt = [c.x, c.y, lo_["z"]]
            new_id = f"S33-NEW-TT-{len(two_tiers)}"
            h7 = h7_try(runs_t, {lo_["id"], up_["id"]}, [(rk, (new_id, pt)) for rk in runs_t])
            rec = {"label": lab, "shift_m": round(dt, 4), "rod_tops": [round(z, 4) for z in tops],
                   "rod_tops_stage3": [round(z, 4) for z in lo_["tops"]], "checks": R,
                   "h7_violations": len(h7["violations"]), "h7_worst": h7["worst"]}
            tried.append(rec)
            if R["ok"] and not h7["violations"]:
                chosen = (T, B, rec, h7)
                break
        it = {"pair": p, "lower": lo_, "upper": up_, "bundles": [bE, bW], "runs": runs_t, "tried": tried,
              "chosen": chosen, "level": E[lo_["id"]]["level"], "wing": E[lo_["id"]]["wing"]}
        two_tiers.append(it)
        if chosen:
            accepted.append({"id": f"two-tier {lo_['id']}/{up_['id']}", "B": chosen[1]})
            h7_rm.update({lo_["id"], up_["id"]})
            for rk in runs_t:
                h7_add[rk].append((f"two-tier {lo_['id']}", [chosen[0]["c"].x, chosen[0]["c"].y, lo_["z"]]))
    log(f"two-tier trapezes: {sum(1 for x in two_tiers if x['chosen'])} of {len(two_tiers)} feasible "
        f"({time.time() - t1:.1f} s); positions: "
        f"{dict(Counter(x['chosen'][2]['label'] for x in two_tiers if x['chosen']))}")

    # ------------------------------------------------------------------ roof stands: moves
    t1 = time.time()
    moves = []

    def run_segment(rk, P):
        V, cum = rg.poly(rk)
        s = project(V, cum, list(P["c"]))
        for k in range(len(V) - 1):
            if cum[k] - 1e-6 <= s <= cum[k + 1] + 1e-6:
                return V, cum, k, s
        return V, cum, None, s

    for p in move_pairs:
        cands = []
        info = OrderedDict()
        for sid in (p["a"], p["b"]):
            e = E[sid]
            if e["type"] != POST_STAND or e["rev"] != "REV5" or sid in retire:
                info[sid] = "not movable (" + ("header stand" if e["type"] == HEADER_STAND else e["type"]) + ")"
                continue
            P = derive_stand(obj(sid), e)
            if not P["rebuild_ok"]:
                info[sid] = f"Stage 3 stand rebuild differs from the saved mesh ({P['rebuild_dev']})"
                continue
            rk = e["data"]["bundle"]
            V, cum, k, s = run_segment(rk, P)
            if k is None or abs(V[k + 1][2] - V[k][2]) > 1e-3:
                info[sid] = "stand not on a horizontal segment of its run"
                continue
            a_, b_ = Vector(V[k]), Vector(V[k + 1])
            if abs((b_ - a_).normalized().dot(P["t"])) < 0.9999:
                info[sid] = "run segment not parallel to the stand axis"
                continue
            sgn = 1.0 if (b_ - a_).dot(P["t"]) > 0 else -1.0
            Lseg = (b_ - a_).length
            es = rg.runs[rk]
            pipes = [x for x in es if x["class"] == "Pipe"]
            dnmax = max(x["dn"] for x in pipes)
            fam = S3.fam_of(pipes[0]["system"])
            R = S3.elbow_r(fam, dnmax, True)
            r_exp = S3.r_out(fam, dnmax, True)
            lo, hi = cum[k] + R + 0.15, cum[k] + Lseg - R - 0.15
            forb = []
            pipe_ext = []
            for x in es:
                s0, s1 = sorted((project(V, cum, x["path"][0]), project(V, cum, x["path"][-1])))
                if x["class"] in ("Valve", "Pipe Accessory") or x.get("plan_symbol") == "TEE":
                    forb.append((s0 - FORBID_VALVE, s1 + FORBID_VALVE))
                if x["class"] == "Pipe" and len(x["path"]) == 2:
                    pipe_ext.append((s0, s1))
            info[sid] = OrderedDict(run=rk, s=round(s, 4), segment=[round(cum[k], 4), round(cum[k] + Lseg, 4)],
                                    r=round(P["r"], 5), r_out_expected=round(r_exp, 5), side=P["side"])
            for flip in (False, True):
                for j in range(0 if flip else 1, int(round(MOVE_MAX / MOVE_STEP)) + 1):
                    for sg in ((1, -1) if j else (1,)):
                        d = sg * j * MOVE_STEP
                        cost = (FLIP_COST if flip else 0.0) + abs(d)
                        cands.append((round(cost, 4), sid, flip, d, P, rk, s, sgn, lo, hi, forb, pipe_ext))
        cands.sort(key=lambda x: (x[0], x[1], x[2], -x[3]))
        n_rule = n_h7 = n_geo = 0
        chosen = None
        why = Counter()
        for cost, sid, flip, d, P, rk, s, sgn, lo, hi, forb, pipe_ext in cands:
            s2 = s + d * sgn
            if not (lo - 1e-9 <= s2 <= hi + 1e-9):
                why["outside the straight segment (elbow radius + 0.15 m)"] += 1
                continue
            if any(f0 < s2 < f1 for f0, f1 in forb):
                why["within 60 mm of a valve / accessory / tee"] += 1
                continue
            if not any(s0 + 0.0205 + ARM_MARGIN <= s2 <= s1 - 0.0205 - ARM_MARGIN for s0, s1 in pipe_ext):
                why["arm not fully under one straight pipe element"] += 1
                continue
            n_rule += 1
            c2 = P["c"] + P["t"] * d
            side2 = -P["side"] if flip else P["side"]
            new_id = "S33-NEW-ST"
            h7 = h7_try([rk], {sid}, [(rk, (new_id, [c2.x, c2.y, c2.z]))])
            if h7["violations"]:
                why["H7 strict span exceeded"] += 1
                continue
            n_h7 += 1
            B = bodies(stand_builder(P, c2, side2))
            ign = ignore_base | {E[sid]["object"]} | ({pkset_of[sid]["object"]} if sid in pkset_of else set())
            Rc = check_support(B, obs, hyd0, rec_by_obj, {rk}, ign, accepted)
            n_geo += 1
            if not Rc["ok"]:
                for k_ in ("h11", "support_clearance", "h3_structure_hvac", "h3_hydronic_hard", "h3_hydronic_soft",
                           "inset_hard"):
                    if Rc[k_]:
                        why[k_] += 1
                continue
            chosen = OrderedDict(sid=sid, flip=flip, shift_m=round(d, 3), cost=cost, P=P, c=c2, side=side2, run=rk,
                                 s_before=round(s, 4), s_after=round(s2, 4), B=B, checks=Rc, h7=h7)
            break
        mv = {"pair": p, "info": info, "chosen": chosen, "candidates": len(cands), "passed_rules": n_rule,
              "passed_h7": n_h7, "geometry_checked": n_geo, "rejections": dict(why)}
        moves.append(mv)
        if chosen:
            retire[chosen["sid"]] = "moved"
            ignore_base.add(E[chosen["sid"]]["object"])
            if chosen["sid"] in pkset_of:
                ignore_base.add(pkset_of[chosen["sid"]]["object"])
            if chosen["sid"] in redesign:
                redesign.remove(chosen["sid"])
            accepted.append({"id": f"moved {chosen['sid']}", "B": chosen["B"]})
            h7_rm.add(chosen["sid"])
            h7_add[chosen["run"]].append((f"moved {chosen['sid']}", [chosen["c"].x, chosen["c"].y, chosen["c"].z]))
    log(f"roof stand moves: {sum(1 for m in moves if m['chosen'])} of {len(moves)} pairs separated "
        f"({time.time() - t1:.1f} s): " + "; ".join(
            f"{m['chosen']['sid']} {'flipped, ' if m['chosen']['flip'] else ''}{m['chosen']['shift_m']:+.2f} m"
            for m in moves if m["chosen"]))

    # ------------------------------------------------------------------ collections, supersede, new supports
    nxt = max(int(e["id"][-5:]) for e in E32)
    steps = []                                 # correction steps in sequence order
    for ap in actions_plan:
        if ap["kind"] == "remove_duplicate":
            steps.append(dict(ap))
    for it in two_tiers:
        steps.append({"kind": "two_tier", "pairs": [it["pair"]], "it": it,
                      "retire": [it["lower"]["id"], it["upper"]["id"]] if it["chosen"] else [], "keep": None})
    for ap in actions_plan:
        if ap["kind"] == "merge":
            steps.append(dict(ap))
    for mv in moves:
        steps.append({"kind": "move", "pairs": [mv["pair"]], "mv": mv,
                      "retire": [mv["chosen"]["sid"]] if mv["chosen"] else [], "keep": None})
    for st in steps:
        if st["kind"] == "two_tier" and st["it"]["chosen"]:
            for sid in st["retire"]:
                retire[sid] = "replaced by a two-tier trapeze"
    levels = sorted({E[sid]["level"] for sid in retire} | {"RF"}, key=S3.lvl_rank)
    C = build_collections33(levels)
    S3.set_exclude(COLL33["SUPERSEDED"], True)
    moved = OrderedDict()
    retired_pk = OrderedDict()
    for sid in retire:
        for oname in [E[sid]["object"]] + ([pkset_of[sid]["object"]] if sid in pkset_of else []):
            moved[oname] = sorted(c.name if c != sc.collection else "<scene collection>"
                                  for c in bpy.data.objects[oname].users_collection)
        if sid in pkset_of:
            retired_pk[pkset_of[sid]["id"]] = sid
    for sid in redesign:
        if sid in pkset_of:
            oname = pkset_of[sid]["object"]
            moved[oname] = sorted(c.name for c in bpy.data.objects[oname].users_collection)
            retired_pk[pkset_of[sid]["id"]] = sid
    nc_before = {name: state_nc(bpy.data.objects[name]) for name in moved}
    sc["HBC_S33_moved"] = json.dumps(moved)
    park_moved(moved)
    log(f"superseded (hidden in {COLL33['SUPERSEDED']}): {len(retire)} supports + {len(retired_pk)} Stage 3.2 packer "
        f"sets = {len(moved)} objects")

    new_sups = []                              # new support items in step order
    j = 0
    for k_step, st in enumerate(steps, 1):
        st["step"] = k_step
        st["new"] = None
        if st["kind"] == "two_tier" and st["it"]["chosen"]:
            it = st["it"]
            T, B, crec, h7 = it["chosen"]
            lo_, up_ = it["lower"], it["upper"]
            elo, eup = E[lo_["id"]], E[up_["id"]]
            j += 1
            eid = f"HSUP-{elo['wing']}-{S3.id_level(elo['level'])}-{nxt + j:05d}"
            c, n, half = T["c"], T["n"], T["half"]
            path = [S3.rnd(c - n * half), S3.rnd(c + n * half)]
            d0 = elo["data"]
            along = round(d0["along_m"] + crec["shift_m"], 3)
            data = OrderedDict(
                bundle=it["bundles"][0], bundles=list(it["bundles"]), segment=d0.get("segment"), index=d0.get("index"),
                along_m=along, spacing_rule=d0.get("spacing_rule"),
                max_spacing_m=min(d0.get("max_spacing_m", 9), eup["data"].get("max_spacing_m", 9)),
                line=d0.get("line"), line_o=d0.get("line_o"), line_t=d0.get("line_t"), size="M10 / 2 x 41x41",
                role="Stage 3.3: one two-tier trapeze replacing the coinciding trapezes of the E (lower tier) and W "
                     "(upper tier) bundles", stage=3.3, replaces=[lo_["id"], up_["id"]], position=crec["label"],
                shift_m=crec["shift_m"],
                tiers=[OrderedDict(bundle=it["bundles"][0], z_lane=round(T["zA"], 4), r_max=round(T["rA"], 5),
                                   lanes=[[round(po, 4), round(rl, 5)] for po, rl in T["lanesA"]],
                                   from_support=lo_["id"]),
                       OrderedDict(bundle=it["bundles"][1], z_lane=round(T["zB"], 4), r_max=round(T["rB"], 5),
                                   lanes=[[round(po, 4), round(rl, 5)] for po, rl in T["lanesB"]],
                                   from_support=up_["id"])],
                rod_tops_z=[round(z, 4) for z in T["tops"]])
            item = {"id": eid, "typ": TWO_TIER, "level": elo["level"], "wing": elo["wing"],
                    "network": it["bundles"][0], "size": "M10 / 2 x 41x41", "path": path, "data": data,
                    "key": f"{elo['key']}|S33", "build": two_tier_builder(T), "B": B, "T": T,
                    "supersedes": [lo_["id"], up_["id"]], "mats": list(obj(lo_["id"]).data.materials),
                    "carried": set(it["runs"]), "runs": it["runs"], "step": k_step, "kind": "two_tier",
                    "checks_design": crec}
            st["new"] = item
            new_sups.append(item)
        elif st["kind"] == "move" and st["mv"]["chosen"]:
            ch = st["mv"]["chosen"]
            e0 = E[ch["sid"]]
            P = ch["P"]
            j += 1
            eid = f"HSUP-{e0['wing']}-{S3.id_level(e0['level'])}-{nxt + j:05d}"
            c2, side2 = ch["c"], ch["side"]
            path = [S3.rnd(c2), S3.rnd(c2 + P["n"] * (side2 * (P["r"] + 0.08)))]
            data = OrderedDict(e0["data"])
            data["along_m"] = round(e0["data"]["along_m"] + ch["shift_m"], 3)
            data["side"] = side2
            data["stage"] = 3.3
            data["role"] = "Stage 3.3: Stage 3 single-post stand moved along its pipe to clear the neighbouring support"
            data["moved_from"] = ch["sid"]
            data["shift_m"] = ch["shift_m"]
            data["side_flipped"] = ch["flip"]
            item = {"id": eid, "typ": POST_STAND, "level": e0["level"], "wing": e0["wing"], "network": e0["network"],
                    "size": e0["size"], "path": path, "data": data, "key": f"{e0['key']}|S33",
                    "build": stand_builder(P, c2, side2), "B": ch["B"], "supersedes": [ch["sid"]],
                    "mats": list(obj(ch["sid"]).data.materials), "carried": {ch["run"]}, "runs": [ch["run"]],
                    "step": k_step, "kind": "move"}
            st["new"] = item
            new_sups.append(item)
    total_new_sup = len(new_sups)
    draw = total32
    for k_, item in enumerate(new_sups, 1):
        geo = S3.Geo()
        item["build"](geo)
        name = obj_name(item["typ"], item["id"])
        ob = make_object33(name, geo, item["mats"], C[("SUP", item["level"])])
        item["object"] = ob.name
        item["geo"] = geo
        bb = S3.bbox_of(geo.v)
        item["bb"] = bb
        props = OrderedDict((("HYD_id", item["id"]), ("HYD_key", item["key"]), ("HYD_class", "Pipe Support"),
                             ("HYD_type", item["typ"]), ("HYD_system", "HSUP"), ("HYD_level", item["level"]),
                             ("HYD_wing", item["wing"]), ("HYD_network", item["network"]), ("HYD_size", item["size"]),
                             ("HYD_flow_ls", 0.0), ("HYD_rev", "REV8"), ("HYD_change", "added"),
                             ("HYD_draw_t", 1.0), ("HYD_cad_layer", "M-HYD-HNGR"), ("BIM_Category", "Pipe Support"),
                             ("HYD_Path", json.dumps(item["path"])), ("HYD_supersedes", json.dumps(item["supersedes"])),
                             ("HYD_s33_step", item["step"])))
        for kk, v in props.items():
            ob[kk] = v
    bpy.context.view_layer.update()
    rec_new = {}
    for item in new_sups:
        rec_new[item["object"]] = {"id": item["id"], "class": "Pipe Support", "key": item["key"], "type": item["typ"]}
    rec_by_obj2 = dict(rec_by_obj)
    rec_by_obj2.update(rec_new)
    log(f"new supports: {total_new_sup} ({sum(1 for x in new_sups if x['kind'] == 'two_tier')} two-tier trapezes, "
        f"{sum(1 for x in new_sups if x['kind'] == 'move')} moved stands)")

    # ------------------------------------------------------------------ H10 before packers, packer design (S32)
    hyd_d = S32.HydIndex(S32.hydronic_objects(extra_skip | {c.name for c in bpy.data.collections
                                                             if re.match(PK_RE, c.name)}))
    sups33 = []
    for item in new_sups:
        ob = bpy.data.objects[item["object"]]
        b = S32.ORIG_TRI(ob)
        sups33.append({"e": {"id": item["id"], "type": item["typ"], "level": item["level"], "wing": item["wing"],
                             "system": "HSUP", "key": item["key"], "draw_order": 0, "bbox": S3.rnd(item["bb"])},
                       "ob": ob, "bvh": b[0], "mats": b[1], "lo": b[2], "hi": b[3], "item": item})
    for sid in redesign:
        ob = obj(sid)
        b = S32.ORIG_TRI(ob)
        sups33.append({"e": E[sid], "ob": ob, "bvh": b[0], "mats": b[1], "lo": b[2], "hi": b[3], "item": None})
    sup_by_id = {s["e"]["id"]: s for s in sups33}
    comps0 = {}

    def comps_of(i):
        if i not in comps0:
            comps0[i] = S32.components(sups33[i]["ob"])
        return comps0[i]
    t1 = time.time()
    lp_b = S32.lp_scan(meta32, sups33, OrderedDict([
        ("s31", lambda i, x, y, zb: S32.ORIG_AIR(sups33[i]["bvh"], sups33[i]["mats"], x, y, zb)),
        ("iv", lambda i, x, y, zb: S32.air_iv(comps_of(i), x, y, zb, S31.LP_REACH))]))
    n_diff_b = sum(1 for x in lp_b if x["gaps"]["s31"] != x["gaps"]["iv"])
    gaps = [x for x in lp_b if x["gaps"]["s31"] is not None and x["gaps"]["s31"] > S31.LP_GAP]
    for x in gaps:
        x["gap"] = x["gaps"]["s31"]
    log(f"H10 before packers (new / re-supported supports): {len(lp_b)} contacts, {len(gaps)} gaps > 1 mm "
        f"(max {max([x['gap'] for x in gaps], default=0) * 1000:.1f} mm); ray scan vs interval form differences "
        f"{n_diff_b} ({time.time() - t1:.1f} s)")
    if n_diff_b:
        raise RuntimeError("Stage 3.1 ray scan and its interval form differ on the new supports")
    D = S32.Designer(sups33, obs, hyd_d, {})
    D.gap_by = {(x["e"]["id"], sups33[x["i"]]["e"]["id"]): x for x in gaps}
    unres_d = []
    for x in gaps:
        res, why = D.design(x)
        x["design"], x["why"] = res, why
        if res is None:
            unres_d.append(x)
    placed = D.placed
    log(f"packer design: {len(placed)} packers for {len(gaps) - len(unres_d)} of {len(gaps)} gaps; without a "
        f"feasible packer: {len(unres_d)}")

    # packer set objects
    by_sup = defaultdict(list)
    for pk in placed:
        by_sup[pk["sid"]].append(pk["uid"])
    order_sid = [it["id"] for it in new_sups] + list(redesign)
    set_sids = [sid for sid in order_sid if sid in by_sup]
    sets = []
    for sid in set_sids:
        s = sup_by_id[sid]
        it = s["item"]
        lvl = s["e"]["level"]
        wing = s["e"]["wing"]
        j += 1
        eid = f"HSUP-{wing}-{S3.id_level(lvl)}-{nxt + j:05d}"
        geo = S3.Geo()
        uids = sorted(by_sup[sid], key=lambda u: (placed[u]["pipe"], placed[u]["ll"]))
        for k, u in enumerate(uids, 1):
            pk = placed[u]
            v0, f0 = len(geo.v), len(geo.f)
            vol, hmax = S32.packer_geo(geo, pk)
            pk.update(id=f"{eid}/P{k:02d}", set_id=eid, vrange=(v0, len(geo.v)), frange=(f0, len(geo.f)),
                      volume=vol, h_max=hmax)
        name = f"HYD_S33_PackerSet_{eid}"
        bb = S3.bbox_of(geo.v)
        skey = it["key"] if it else E[sid]["key"]
        key = f"{skey}|PK"
        ob = make_object33(name, geo, [galv], C[("PK", lvl)])
        for u in uids:
            placed[u]["object"] = ob.name
        nk = Counter(placed[u]["kind"] for u in uids)
        network = it["network"] if it else E[sid]["network"]
        props = OrderedDict((("HYD_id", eid), ("HYD_key", key), ("HYD_class", "Support Packer Set"),
                             ("HYD_type", PACKER_TYPE), ("HYD_system", "HSUP"), ("HYD_level", lvl),
                             ("HYD_wing", wing), ("HYD_network", network), ("HYD_size", PACKER_SIZE),
                             ("HYD_rev", "REV8"), ("HYD_change", "added"), ("HYD_draw_t", 1.0),
                             ("HYD_cad_layer", "M-HYD-HNGR"), ("BIM_Category", "Support Packer Set"),
                             ("HYD_parent_support", sid), ("HYD_packers", len(uids)),
                             ("HYD_cradles", nk.get("cradle", 0)), ("HYD_flat_packers", nk.get("flat", 0))))
        for kk, v in props.items():
            ob[kk] = v
        spath = it["path"] if it else E[sid]["path"]
        ob["HYD_Path"] = json.dumps([S3.rnd(Vector(spath[0])), S3.rnd(Vector(spath[-1]))])
        sets.append({"id": eid, "support": sid, "uids": uids, "object": ob.name, "bb": bb, "level": lvl,
                     "wing": wing, "key": key, "network": network, "path": spath,
                     "support_type": it["typ"] if it else E[sid]["type"], "redesign": it is None})
    set_of_sid = {st["support"]: st for st in sets}
    for pk in placed:
        pk["shared_sup_objs"] = []
    bpy.context.view_layer.update()
    log(f"packer sets: {len(sets)} ({sets[0]['id'] if sets else '-'} .. {sets[-1]['id'] if sets else '-'}), "
        f"{len(placed)} packers")

    # ------------------------------------------------------------------ REV8 checks on the saved meshes
    # H10 after (interval form with packers) + unmodified ray scan cross-check (packers SEP clear)
    pk_comps = defaultdict(list)
    sidx = {s["e"]["id"]: i for i, s in enumerate(sups33)}
    for pk in placed:
        cs = S32.components(bpy.data.objects[pk["object"]], mat_override=1, vranges=[pk["vrange"]])
        pk_comps[sidx[pk["sid"]]].append((pk, cs))
    comps8 = {}

    def comps8_of(i):
        if i not in comps8:
            comps8[i] = comps_of(i) + [c for pk, cs in pk_comps.get(i, []) for c in cs]
        return comps8[i]
    sep_tri = {}

    def sep_of(i):
        if i in sep_tri:
            return sep_tri[i]
        s = sups33[i]
        if i not in pk_comps:
            sep_tri[i] = (s["bvh"], s["mats"])
            return sep_tri[i]
        ob = s["ob"]
        me = ob.data
        me.calc_loop_triangles()
        mw = ob.matrix_world
        V = [mw @ v.co for v in me.vertices]
        Tr = [tuple(t.vertices) for t in me.loop_triangles]
        Mt = [t.material_index for t in me.loop_triangles]
        for pk, cs in pk_comps[i]:
            PV, polys = S32.packer_mesh(bpy.data.objects[pk["object"]], pk)
            zlo = min(v.z for v in PV)
            n0 = len(V)
            V += [Vector((v.x, v.y, v.z + SEP if abs(v.z - zlo) < 1e-7 else v.z - SEP)) for v in PV]
            for pp in polys:
                for k in range(1, len(pp) - 1):
                    Tr.append((n0 + pp[0], n0 + pp[k], n0 + pp[k + 1]))
                    Mt.append(1)
        sep_tri[i] = (BVHTree.FromPolygons(V, Tr), Mt)
        return sep_tri[i]
    t1 = time.time()
    lp_a = S32.lp_scan(meta32, sups33, OrderedDict([
        ("iv", lambda i, x, y, zb: S32.air_iv(comps8_of(i), x, y, zb, S31.LP_REACH)),
        ("s31_sep", lambda i, x, y, zb: S32.ORIG_AIR(*sep_of(i), x, y, zb))]))
    agg_a, agg_sep = S32.lp_aggregate(lp_a, "iv"), S32.lp_aggregate(lp_a, "s31_sep")
    disagree = sum(1 for x in lp_a if (x["gaps"]["iv"] is not None and x["gaps"]["iv"] > S31.LP_GAP) !=
                   (x["gaps"]["s31_sep"] is not None and x["gaps"]["s31_sep"] > S31.LP_GAP))
    h10 = OrderedDict(contacts_before=len(lp_b), gaps_before=len(gaps),
                      max_gap_before_mm=round(max([x["gap"] for x in gaps], default=0) * 1000, 1),
                      contacts_after=agg_a["pairs"], gaps_after=agg_a["pairs_gap_gt_1mm"],
                      max_gap_after_mm=agg_a["max_gap_mm"], residual_le_1mm=agg_a["pairs_with_residual_air_le_1mm"],
                      max_residual_mm=agg_a["max_residual_air_mm"], cross_check_gaps=agg_sep["pairs_gap_gt_1mm"],
                      cross_check_disagreeing=disagree, supports=len(sups33),
                      contacts_by_support=dict(Counter(x["se"]["id"] for x in lp_a)),
                      seconds=round(time.time() - t1, 1))
    log(f"H10 after packers: {agg_a['pairs']} contacts, {agg_a['pairs_gap_gt_1mm']} gaps > 1 mm; residual <= 1 mm at "
        f"{agg_a['pairs_with_residual_air_le_1mm']} (max {agg_a['max_residual_air_mm']} mm); unmodified ray scan "
        f"{agg_sep['pairs_gap_gt_1mm']} gaps, disagreeing {disagree}")
    after_of = {(x["e"]["id"], x["se"]["id"]): x for x in lp_a}
    pipe_bvh_cache = {}

    def pipe_bvh(name):
        if name not in pipe_bvh_cache:
            pipe_bvh_cache[name] = S32.ORIG_TRI(bpy.data.objects[name])[0]
        return pipe_bvh_cache[name]
    contacts = S32.check_contacts(placed, sup_by_id, pipe_bvh) if placed else {"summary": "no packers", "failed": []}
    log(f"packer contacts: {contacts['summary']}")
    runs_of_support = defaultdict(set)
    for x in lp_a:
        r = S3.run_of(x["e"]["key"])
        if r:
            runs_of_support[x["se"]["id"]].add(r)
    pclash = S32.check_clashes(placed, obs, hyd_d, rec_by_obj2, runs_of_support) if placed else \
        OrderedDict(summary="no packers", hard=0, containment=0, soft=0, failed_packers=[], failed_reason={})
    log(f"packer clashes: {pclash['summary']}")

    # supports on the saved meshes: identical to the checked geometry, H3 / inset / H11 / clearance vs everything
    hyd_f = S32.HydIndex(S32.hydronic_objects(extra_skip))
    for st in sets:
        rec_by_obj2[st["object"]] = {"id": st["id"], "class": "Support Packer Set", "key": st["key"]}
    sup_final = OrderedDict()
    for item in new_sups:
        ob = bpy.data.objects[item["object"]]
        ok_m, dev = mesh_match(ob, item["geo"], 1e-5)
        own_pk = {set_of_sid[item["id"]]["object"]} if item["id"] in set_of_sid else set()
        R = check_support(item["B"], obs, hyd_f, rec_by_obj2, item["carried"], own_pk | {item["object"]})
        sup_final[item["id"]] = OrderedDict(saved_mesh_identical=ok_m, max_dev_m=dev, checks=R)
        item["final"] = sup_final[item["id"]]
    n_sup_ok = sum(1 for v in sup_final.values() if v["saved_mesh_identical"] and v["checks"]["ok"])
    log(f"new supports on the saved meshes: {n_sup_ok} of {len(sup_final)} pass (H3, 0.2 mm inset, H11, 25 mm to other "
        f"supports); pairs tested {sum(v['checks']['pairs_tested'] for v in sup_final.values())}")
    # the 35 pairs at REV8 and H11 of every kept member against its neighbours
    retired_ids = set(retire)
    pairs_rev8 = []
    for p in pairs:
        act = [s_ for s_ in (p["a"], p["b"]) if s_ not in retired_ids]
        if len(act) == 2:
            pairs_rev8.append(("both active", overlap(p["a"], p["b"])))
        else:
            pairs_rev8.append((f"{', '.join(s_ for s_ in (p['a'], p['b']) if s_ in retired_ids)} superseded", False))
    kept = sorted({s_ for p in pairs for s_ in (p["a"], p["b"]) if s_ not in retired_ids})
    h11_kept = OrderedDict()
    for sid in kept:
        ob = obj(sid)
        bb, bv = sbvh(sid)
        hits = []
        for i in hyd_f.query(bb, 0.0):
            o2 = hyd_f.objs[i]
            r2 = rec_by_obj2.get(o2.name)
            if o2.name == ob.name or not r2 or r2["class"] != "Pipe Support":
                continue
            if S3.aabb_hit(bb, hyd_f.bb[i], 0.0) and bv.overlap(hyd_f.bvh(i)):
                hits.append(r2["id"])
        h11_kept[sid] = hits
    n_h11_kept = sum(1 for v in h11_kept.values() if v)
    log(f"REV8 35 pairs: still intersecting {sum(1 for x in pairs_rev8 if x[1])}; kept members intersecting any "
        f"support: {n_h11_kept} of {len(kept)}")

    # strict H7 on every run touched, BEFORE (REV7) and AFTER (REV8)
    aff_runs = OrderedDict()
    for st in steps:
        for sid in st["retire"]:
            for b in bundles_of(E[sid]):
                for rk in rg.runs_of_bundle(b):
                    aff_runs[rk] = True
        if st.get("new"):
            for rk in st["new"]["runs"]:
                aff_runs[rk] = True
    aff_runs = sorted(aff_runs)
    new_recs_h7 = []
    for item in new_sups:
        new_recs_h7.append({"id": item["id"], "type": item["typ"], "key": item["key"], "path": item["path"],
                            "data": item["data"]})
    sup8 = [e for e in sup_recs if e["id"] not in retired_ids] + new_recs_h7
    spans8 = SpanCheck(rg, sup8, hangers31)
    h7_before = spans7.check(aff_runs)
    h7_after = spans8.check(aff_runs)
    log(f"strict H7 on {len(aff_runs)} touched runs: REV7 {len(h7_before['violations'])} violations (worst "
        f"{h7_before['worst']['ratio'] if h7_before['worst'] else '-'}), REV8 {len(h7_after['violations'])} (worst "
        f"{h7_after['worst']['ratio'] if h7_after['worst'] else '-'})")

    # load transfer
    def fam_run(rk):
        return S3.fam_of(next(x["system"] for x in rg.runs[rk] if x["class"] == "Pipe"))

    def trib(sp_check, rk, sid):
        sps = sp_check.spans(rk)
        L = [sp["L"] for sp in sps if sid in (sp["from"], sp["to"])]
        dn = [sp["dn"] for sp in sps if sid in (sp["from"], sp["to"])]
        return (sum(L) / 2 if L else 0.0), (min(dn) if dn else None), L
    loads_tt = []
    for item in new_sups:
        if item["kind"] != "two_tier":
            continue
        lanes = []
        for rk in item["runs"]:
            tl, dn, L = trib(spans8, rk, item["id"])
            if not L:
                continue
            kgm = S31.pipe_kg_m(fam_run(rk), dn)
            lanes.append(OrderedDict(run=rk, dn=dn, spans_m=L, tributary_m=round(tl, 3), kg_per_m=round(kgm, 2),
                                     load_kN=round(kgm * tl * G / 1000, 4)))
        old = []
        for sid in item["supersedes"]:
            for b in bundles_of(E[sid]):
                for rk in rg.runs_of_bundle(b):
                    tl, dn, L = trib(spans7, rk, sid)
                    if L:
                        old.append(S31.pipe_kg_m(fam_run(rk), dn) * tl * G / 1000)
        self_kN = mesh_volume(item["geo"]) * STEEL_RHO * G / 1000
        pk_kN = sum(placed[u]["volume"] for u in by_sup.get(item["id"], [])) * STEEL_RHO * G / 1000
        rod = (sum(x["load_kN"] for x in lanes) + self_kN + pk_kN) / 2
        loads_tt.append(OrderedDict(support=item["id"], lanes=lanes, pipe_load_kN=round(sum(x["load_kN"] for x in lanes), 4),
                                    self_weight_kN_solid_model=round(self_kN, 4), packers_kN=round(pk_kN, 4),
                                    rod_load_kN=round(rod, 4), rod_capacity_kN=S31.ROD_CAPACITY_KN,
                                    fixing_capacity_kN_assumed=S31.ANCHOR_CAPACITY_KN,
                                    rev7_pipe_load_two_trapezes_kN=round(sum(old), 4), rev7_rods=4, rev8_rods=2,
                                    ok=rod <= min(S31.ROD_CAPACITY_KN, S31.ANCHOR_CAPACITY_KN)))
    loads_st = []
    for item in new_sups:
        if item["kind"] != "move":
            continue
        rk = item["runs"][0]
        sid0 = item["supersedes"][0]
        tl8, dn8, L8 = trib(spans8, rk, item["id"])
        tl7, dn7, L7 = trib(spans7, rk, sid0)
        fam = fam_run(rk)
        kgm8, kgm7 = S31.pipe_kg_m(fam, dn8 or dn7), S31.pipe_kg_m(fam, dn7 or dn8)
        F8, F7 = kgm8 * tl8 * G / 1000, kgm7 * tl7 * G / 1000
        loads_st.append(OrderedDict(support=item["id"], replaces=sid0, run=rk, dn=dn8, spans_rev7_m=L7, spans_rev8_m=L8,
                                    tributary_rev7_m=round(tl7, 3), tributary_rev8_m=round(tl8, 3),
                                    load_rev7_kN=round(F7, 4), load_rev8_kN=round(F8, 4)))
    # reference: tributary loads of every active single-post stand (Stage 3 design range, REV7)
    ref_F = []
    for e in sup_recs:
        if e["type"] != POST_STAND or e["id"] in retired_ids:
            continue
        rk = e["data"]["bundle"]
        tl, dn, L = trib(spans7, rk, e["id"])
        if L and dn:
            ref_F.append(S31.pipe_kg_m(fam_run(rk), dn) * tl * G / 1000)
    max_st = max([x["load_rev8_kN"] for x in loads_st], default=0.0)
    loads = OrderedDict(
        two_tier=loads_tt, max_rod_load_kN=max([x["rod_load_kN"] for x in loads_tt], default=0.0),
        rod_capacity_kN=S31.ROD_CAPACITY_KN, fixing_capacity_kN_assumed=S31.ANCHOR_CAPACITY_KN,
        two_tier_over_capacity=sum(1 for x in loads_tt if not x["ok"]),
        moved_stands=loads_st, max_moved_stand_load_kN=round(max_st, 4),
        single_post_stands_rev7_max_kN=round(max(ref_F, default=0.0), 4), single_post_stands_checked=len(ref_F),
        moved_within_stage3_range=max_st <= max(ref_F, default=0.0) + 1e-9,
        method="unfactored dead load (pipe + water + insulation, Stage 3.1 pipe_kg_m) x tributary length (half of "
               "the adjacent REV8 spans); two-tier rods: lanes of both tiers + solid-model self weight (upper bound) "
               "+ packers, shared by 2 rods; moved stands compared with the REV7 load of the stand they replace and "
               "with the range of all single-post stands of the Stage 3 design")
    log(f"loads: two-tier rod max {loads['max_rod_load_kN']:.3f} kN (rod {S31.ROD_CAPACITY_KN} kN, fixing "
        f"{S31.ANCHOR_CAPACITY_KN} kN assumed), over {loads['two_tier_over_capacity']}; moved stands max "
        f"{max_st:.3f} kN vs Stage 3 single-post range max {loads['single_post_stands_rev7_max_kN']:.3f} kN")

    # packer bearing (Stage 3.2 method)
    for pk in placed:
        fam = S3.fam_of(pk["sysc"])
        kgm = S31.pipe_kg_m(fam, pk["dn"])
        Ls = S3.support_spacing(pk["dn"])
        F = kgm * G * Ls
        A = (pk["t1"] - pk["t0"]) * 2 * pk["wn"]
        pk["load"] = OrderedDict(pipe_kg_m=round(kgm, 2), tributary_m=Ls, load_kN=round(F / 1000, 4),
                                 bearing_area_m2=round(A, 6), bearing_kPa=round(F / A / 1000, 1),
                                 mass_kg=round(pk["volume"] * STEEL_RHO, 3))
    cradle_kpa = [pk["load"]["bearing_kPa"] for pk in placed if pk["kind"] == "cradle"]
    loads["packers_max_insulation_kPa"] = max(cradle_kpa, default=0.0)
    loads["packers_insulation_allowable_kPa_assumed"] = S32.INSERT_BEARING_KPA
    loads["packers_over_allowable"] = sum(1 for v in cradle_kpa if v > S32.INSERT_BEARING_KPA)

    # ------------------------------------------------------------------ findings, issues, actions
    bad_pk = {f.split(":")[0] for f in contacts["failed"]} | set(pclash["failed_packers"])
    sup_ok = {}
    for item in new_sups:
        sid = item["id"]
        mine = [x for x in lp_a if x["se"]["id"] == sid]
        h10ok = bool(mine) and all(x["gaps"]["iv"] is not None and x["gaps"]["iv"] <= S31.LP_GAP and
                                   x["gaps"]["s31_sep"] is not None and x["gaps"]["s31_sep"] <= S31.LP_GAP for x in mine)
        pk_ok = not any(placed[u]["id"] in bad_pk for u in by_sup.get(sid, []))
        fin = item["final"]
        sup_ok[sid] = OrderedDict(saved_mesh=fin["saved_mesh_identical"], checks=fin["checks"]["ok"], h10=h10ok,
                                  packers=pk_ok, contacts=len(mine))
        sup_ok[sid]["ok"] = all(v for k, v in sup_ok[sid].items() if k != "contacts")
    for sid in redesign:
        mine = [x for x in lp_a if x["se"]["id"] == sid]
        h10ok = bool(mine) and all(x["gaps"]["iv"] is not None and x["gaps"]["iv"] <= S31.LP_GAP for x in mine)
        pk_ok = not any(placed[u]["id"] in bad_pk for u in by_sup.get(sid, []))
        sup_ok[sid] = OrderedDict(saved_mesh=True, checks=True, h10=h10ok, packers=pk_ok, contacts=len(mine),
                                  ok=h10ok and pk_ok)
    h7_ok = not h7_after["violations"]
    f33 = []
    issue_def = OrderedDict([
        ("duplicate", ("S33-ISS-001", "duplicate Stage 3 roof stands (S32-OBS-001)")),
        ("trapeze", ("S33-ISS-002", "coinciding trapeze hangers of the E and W bundles at the riser exits "
                                    "(S32-OBS-002)")),
        ("roof", ("S33-ISS-003", "intersecting roof stands / stand vs header stand (S32-OBS-002)"))])
    step_of_pair = {}
    for st in steps:
        for p in st["pairs"]:
            step_of_pair[(p["a"], p["b"])] = st
    for n, (p, (state8, inter8)) in enumerate(zip(pairs, pairs_rev8), 1):
        st = step_of_pair.get((p["a"], p["b"]))
        fid = f"S33-F-{n:03d}"
        fail = []
        if inter8:
            fail.append("the pair still intersects at REV8")
        if st is None or (st["kind"] in ("two_tier", "move") and st.get("new") is None):
            why_ = "no feasible correction"
            if st and st["kind"] == "move":
                why_ = "no feasible stand position: " + json.dumps(st["mv"]["rejections"])
            elif st and st["kind"] == "two_tier":
                why_ = "no feasible two-tier position: " + "; ".join(
                    f"{x['label']}: " + ", ".join(k for k in ("h3_structure_hvac", "h3_hydronic_hard",
                                                               "h3_hydronic_soft", "inset_hard", "h11",
                                                               "support_clearance") if x["checks"][k]) +
                    (f", H7 {x['h7_violations']}" if x["h7_violations"] else "") for x in st["it"]["tried"])
            fail.append(why_)
        else:
            if st.get("new") and not sup_ok[st["new"]["id"]]["ok"]:
                fail.append(f"new support {st['new']['id']} fails: " + json.dumps(
                    {k: v for k, v in sup_ok[st["new"]["id"]].items() if v is False}))
            if st["kind"] == "remove_duplicate" and st["keep"] in sup_ok and not sup_ok[st["keep"]]["ok"]:
                fail.append(f"redesigned packers of {st['keep']} fail")
            runs_here = set(st["new"]["runs"]) if st.get("new") else {rk for sid in st["retire"] for b in bundles_of(E[sid])
                                                                       for rk in rg.runs_of_bundle(b)}
            v_here = [v for v in h7_after["violations"] if v["run"] in runs_here]
            if v_here:
                fail.append(f"H7 strict: {len(v_here)} span(s) over the limit on the runs touched")
        for s_ in (p["a"], p["b"]):
            if s_ in h11_kept and h11_kept[s_]:
                fail.append(f"{s_} intersects {', '.join(h11_kept[s_])}")
        cat = p["cat"]
        f33.append(OrderedDict(fid=fid, p=p, issue=issue_def[cat][0], step=st, state8=state8,
                               status="RESOLVED" if not fail else "UNRESOLVED", fail=fail))
    n_res = sum(1 for x in f33 if x["status"] == "RESOLVED")
    log(f"findings: {len(f33)} (H11, REV7) -> resolved {n_res}, unresolved {len(f33) - n_res}")

    # ------------------------------------------------------------------ records
    nsteps = len(steps)
    new_recs = []
    rec_of = {}
    for st in steps:
        objs_step = []
        if st.get("new"):
            objs_step.append(("sup", st["new"]))
        for sid in ([st["new"]["id"]] if st.get("new") else []) + ([st["keep"]] if st["kind"] == "remove_duplicate"
                                                                  else []):
            if sid in set_of_sid:
                objs_step.append(("pk", set_of_sid[sid]))
        for kind, x in objs_step:
            draw += 1
            if kind == "sup":
                bb = x["bb"]
                rec = OrderedDict(
                    id=x["id"], draw_order=draw, **{"class": "Pipe Support"}, type=x["typ"], plan_symbol="HANGER",
                    system="HSUP", system_name="Hydronic Supports", family=None, level=x["level"], wing=x["wing"],
                    network=x["network"], size=x["size"], dn=None, flow_ls=0.0, length_m=0.0, velocity_ms=None,
                    dp_Pa_m=None, insulation_mm=None, parent=None, path=x["path"],
                    plan_path=[[p_[0], p_[1]] for p_ in x["path"]], z_range=[round(bb[2], 3), round(bb[5], 3)],
                    rev="REV8", change="added", rev0_draw_order=None, supersedes=x["supersedes"], issues=[],
                    object=x["object"], cad_layer="M-HYD-HNGR", bbox=S3.rnd(bb, 3), draw_t=1.0, phase=33, key=x["key"],
                    data=x["data"], stage=3.3, s33_step=st["step"], s33_t=round(st["step"] / max(1, nsteps), 5))
                bpy.data.objects[x["object"]]["HYD_draw_order"] = draw
            else:
                bb = x["bb"]
                pks = [placed[u] for u in x["uids"]]
                rec = OrderedDict(
                    id=x["id"], draw_order=draw, **{"class": "Support Packer Set"}, type=PACKER_TYPE,
                    plan_symbol="PACKER", system="HSUP", system_name="Hydronic Supports", family=None,
                    level=x["level"], wing=x["wing"], network=x["network"], size=PACKER_SIZE, dn=None, flow_ls=0.0,
                    length_m=0.0, velocity_ms=None, dp_Pa_m=None, insulation_mm=None, parent=x["support"],
                    path=[S3.rnd(Vector(x["path"][0])), S3.rnd(Vector(x["path"][-1]))],
                    plan_path=[[round(x["path"][0][0], 3), round(x["path"][0][1], 3)],
                               [round(x["path"][-1][0], 3), round(x["path"][-1][1], 3)]],
                    z_range=[round(bb[2], 4), round(bb[5], 4)], rev="REV8", change="added", rev0_draw_order=None,
                    supersedes=[pkset_of[x["support"]]["id"]] if x["redesign"] and x["support"] in pkset_of else None,
                    issues=[], object=x["object"], cad_layer="M-HYD-HNGR", bbox=S3.rnd(bb, 4), draw_t=1.0, phase=33,
                    key=x["key"], data=OrderedDict(
                        support=x["support"], support_type=x["support_type"],
                        role="Stage 3.3 packers (rule H10) of a " + ("re-supported unchanged support (duplicate stand "
                                                                      "removed)" if x["redesign"] else "new support"),
                        stage=3.3, packers=len(pks), cradles=sum(1 for q in pks if q["kind"] == "cradle"),
                        flat_packers=sum(1 for q in pks if q["kind"] == "flat"),
                        steel_kg=round(sum(q["volume"] for q in pks) * STEEL_RHO, 3),
                        items=[OrderedDict(
                            id=q["id"], kind=q["kind"], pipe=q["pipe"], pipe_key=q["pipe_key"], dn=q["dn"],
                            above="insulation" if q["kind"] == "cradle" else "saddle",
                            below="support steel" if q.get("below_mat", 0) == 0 else "saddle",
                            z_bottom=round(q["ll"], 5), z_top_centre=round(q["hh"], 5),
                            gap_filled_mm=round((q["hh"] - q["ll"]) * 1000, 2), max_height_mm=round(q["h_max"] * 1000, 2),
                            length_mm=round((q["t1"] - q["t0"]) * 1000, 1), width_mm=round(2 * q["wn"] * 1000, 1),
                            centre=S3.rnd(q["q"] + q["u"] * ((q["t0"] + q["t1"]) / 2), 4), axis=S3.rnd(q["u"], 5),
                            contact=q.get("contact"), load=q.get("load"), shared_with=q["shared_by"]) for q in pks]),
                    stage=3.3, s33_step=st["step"], s33_t=round(st["step"] / max(1, nsteps), 5))
                bpy.data.objects[x["object"]]["HYD_draw_order"] = draw
                bpy.data.objects[x["object"]]["HYD_s33_step"] = st["step"]
            new_recs.append(rec)
            rec_of[rec["id"]] = rec
    fids_of_sid = defaultdict(list)
    for x in f33:
        for s_ in (x["p"]["a"], x["p"]["b"]):
            fids_of_sid[s_].append(x["fid"])
    for x in f33:
        st = x["step"]
        if st and st.get("new"):
            rec_of[st["new"]["id"]]["issues"] = sorted(set(rec_of[st["new"]["id"]]["issues"]) | {x["issue"]})
            bpy.data.objects[st["new"]["object"]]["HYD_issues"] = ",".join(rec_of[st["new"]["id"]]["issues"])

    # ------------------------------------------------------------------ actions, markers
    actions = []
    act_of_step = {}
    for st in steps:
        if st["kind"] in ("two_tier", "move") and not st.get("new"):
            continue
        aid = f"S33-A{st['step']:03d}"
        act_of_step[st["step"]] = aid
        fids = [x["fid"] for x in f33 if x["step"] is st and x["status"] == "RESOLVED"]
        new_id = st["new"]["id"] if st.get("new") else None
        pk_new = set_of_sid.get(new_id or st.get("keep") or "", {}).get("id") if (new_id or st.get("keep")) else None
        pk_old = [pkset_of[s_]["id"] for s_ in st["retire"] if s_ in pkset_of]
        if st["kind"] == "remove_duplicate" and st["keep"] in pkset_of:
            pk_old.append(pkset_of[st["keep"]]["id"])
        if st["kind"] == "remove_duplicate":
            title = (f"Duplicate stand {st['retire'][0]} superseded (same stand as {st['keep']}, 10 mm apart); new packer "
                     f"set {pk_new} centred on {st['keep']}")
        elif st["kind"] == "merge":
            title = f"Stands {st['keep']} / {st['retire'][0]} merged into {st['keep']} (0.10 m apart on one straight pipe)"
        elif st["kind"] == "two_tier":
            title = (f"Two-tier trapeze {new_id} ({st['new']['data']['position']}) replaces {st['retire'][0]} / "
                     f"{st['retire'][1]} ({st['new']['level']} {st['new']['wing']})")
        else:
            ch = st["mv"]["chosen"]
            title = (f"Stand {ch['sid']} moved {ch['shift_m']:+.2f} m along {ch['run']}"
                     f"{' and to the other side of the pipe' if ch['flip'] else ''} -> {new_id}")
        actions.append(OrderedDict(
            id=aid, round=12, stage=3.3, detected_in="REV7", applied_in="REV8", kind=st["kind"], title=title,
            parameters=OrderedDict(superseded=st["retire"], superseded_packer_sets=pk_old, kept=st.get("keep"),
                                   new_support=new_id, new_packer_set=pk_new,
                                   shift_m=(st["mv"]["chosen"]["shift_m"] if st["kind"] == "move" else
                                            st["new"]["data"]["shift_m"] if st["kind"] == "two_tier" else None)),
            findings=fids, requires_structural_approval=False,
            approval_items=(["two-tier hanger rods / soffit fixings - support submittal"] if st["kind"] == "two_tier"
                            else [])))
    markers = {"open": 0, "resolved": 0, "unresolved": 0}
    for x in f33:
        p = x["p"]
        boxes = [S3.rnd(E[p["a"]]["bbox"]), S3.rnd(E[p["b"]]["bbox"])]
        lvl = E[p["a"]]["level"]
        props = {"HYD_issue": x["issue"], "HYD_finding": x["fid"], "HYD_rule": "H11", "HYD_level": lvl,
                 "HYD_wing": E[p["a"]]["wing"], "HYD_pair": f"{p['a']} / {p['b']}"}
        x["marker_open"] = marker33(f"HYD_S33_ISSUE_{x['fid']}_OPEN_REV7", boxes, M["MK_OPEN"], C["OPEN"],
                                    dict(props, HYD_marker="open_rev7_h11", HYD_status="OPEN", HYD_detected_in="REV7"))
        markers["open"] += 1
        st = x["step"]
        fin = []
        if st and st.get("new"):
            fin.append(S3.rnd(st["new"]["bb"]))
        for s_ in (p["a"], p["b"]):
            if s_ not in retired_ids:
                fin.append(S3.rnd(E[s_]["bbox"]))
        if x["status"] == "RESOLVED":
            x["marker_final"] = marker33(f"HYD_S33_ISSUE_{x['fid']}_RESOLVED_REV8", fin, M["MK_OK"], C["RESOLVED"],
                                         dict(props, HYD_marker="resolved_rev8", HYD_status="RESOLVED"))
            markers["resolved"] += 1
        else:
            x["marker_final"] = marker33(f"HYD_S33_ISSUE_{x['fid']}_UNRESOLVED_REV8", fin or boxes, M["MK_OPEN"],
                                         C["UNRESOLVED"], dict(props, HYD_marker="unresolved_rev8", HYD_status="UNRESOLVED"))
            markers["unresolved"] += 1

    # ------------------------------------------------------------------ detail camera, visibility
    cam_cands = []
    L3 = site.lv(2)["code"]
    for item in new_sups:
        if item["kind"] == "two_tier" and item["level"] == L3:
            own = {item["object"]} | ({set_of_sid[item["id"]]["object"]} if item["id"] in set_of_sid else set())
            own |= {u["pipe_obj"] for u in placed if u["sid"] == item["id"]}
            cam_cands.append({"id": item["id"], "T": item["T"], "own": own})
    cam, cam_info = detail_camera33(site, C, obs, hyd_f, cam_cands)
    log(f"detail camera: {cam.name if cam else cam_info.get('note')}")
    vis_prev = OrderedDict()
    vl = bpy.context.view_layer.layer_collection
    for name in S32.marker_collections_all():
        lc = S3.find_lc(vl, name)
        vis_prev[name] = bool(lc.exclude) if lc else None
    for name in list(vis_prev) + marker_collections33() + [COLL33["SUPERSEDED"]]:
        S3.set_exclude(name, True)
    sc["HBC_S33_prev_visibility"] = json.dumps(vis_prev)
    sc["HBC_S33_prev_stage"] = stage_now
    visibility = OrderedDict((k, {"before": v, "after": True}) for k, v in vis_prev.items())
    for k in ("OPEN", "RESOLVED", "UNRESOLVED", "SUPERSEDED"):
        visibility[COLL33[k]] = {"before": None, "after": True}

    # ------------------------------------------------------------------ quantities
    sup_active8 = [e for e in sup_recs if e["id"] not in retired_ids] + [rec_of[x["id"]] for x in new_sups]
    pk_recs7 = [e for e in E32 if e["class"] == "Support Packer Set"]
    pk_active8 = [e for e in pk_recs7 if e["id"] not in retired_pk] + [rec_of[s["id"]] for s in sets]
    by_type7 = Counter(e["type"] for e in sup_recs)
    if dict(by_type7) != dict(Q32["supports"]["by_type"]) or len(sup_recs) != Q32["summary"]["supports"]:
        raise RuntimeError("Stage 3.2 support quantities do not match the support records")
    by_type8 = Counter(e["type"] for e in sup_active8)
    by_level8 = Counter(e["level"] for e in sup_active8)
    rods_delta = 2 * sum(1 for x in new_sups if x["kind"] == "two_tier") - 2 * sum(
        1 for sid in retired_ids if E[sid]["type"] == TRAPEZE)
    n_pk7 = sum(e["data"]["packers"] for e in pk_recs7)
    if n_pk7 != Q32["summary"]["support_packers"] or len(pk_recs7) != Q32["summary"]["support_packer_sets"]:
        raise RuntimeError("Stage 3.2 packer quantities do not match the packer set records")
    n_pk8 = sum(e["data"]["packers"] for e in pk_active8)
    steel8 = round(sum(e["data"]["steel_kg"] for e in pk_active8), 2)
    Q8 = OrderedDict(Q32)
    Q8["stage"] = 3.3
    Q8["title"] = "Heating and cooling (hydronic) quantities - Stage 3.3 (REV8)"
    Q8["revision"] = "REV8"
    supq = OrderedDict(Q32["supports"])
    supq["by_type"] = OrderedDict(sorted(by_type8.items()))
    supq["by_level"] = OrderedDict(sorted(by_level8.items(), key=lambda kv: S3.lvl_rank(kv[0])))
    supq["hanger_rods"] = Q32["supports"]["hanger_rods"] + rods_delta
    Q8["supports"] = supq
    summ = OrderedDict(Q32["summary"])
    n_active8 = total32 - len(retire) - len(retired_pk) + len(new_recs)
    summ["elements"] = n_active8
    summ["supports"] = len(sup_active8)
    summ["hanger_rods"] = supq["hanger_rods"]
    summ["support_packer_sets"] = len(pk_active8)
    summ["support_packers"] = n_pk8
    summ["support_packer_steel_kg"] = steel8
    summ["element_records_incl_superseded"] = total32 + len(new_recs)
    summ["elements_superseded_stage3_3"] = len(retire) + len(retired_pk)
    Q8["summary"] = summ
    qdelta = OrderedDict()
    for k in summ:
        a7, a8 = Q32["summary"].get(k, total32 if k == "element_records_incl_superseded" else
                                    0 if k == "elements_superseded_stage3_3" else None), summ[k]
        qdelta[k] = {"REV7": a7, "REV8": a8,
                     "delta": round(a8 - a7, 2) if isinstance(a7, (int, float)) and isinstance(a8, (int, float)) else None}
    tt_n = sum(1 for x in new_sups if x["kind"] == "two_tier")
    mv_n = sum(1 for x in new_sups if x["kind"] == "move")
    s33q = OrderedDict(
        supports_superseded=len(retire), supports_superseded_by_type=dict(Counter(E[s]["type"] for s in retire)),
        supports_added=len(new_sups), supports_added_by_type=dict(Counter(x["typ"] for x in new_sups)),
        two_tier_trapezes=tt_n, moved_stands=mv_n,
        removed_duplicates=sum(1 for v in retire.values() if v == "duplicate"),
        merged_stands=sum(1 for v in retire.values() if v == "merged"),
        hanger_rods_delta=rods_delta,
        upper_tier_nuts_added=2 * tt_n,
        packer_sets_superseded=len(retired_pk), packers_superseded=sum(pkset_of[s]["data"]["packers"] for s in
                                                                         retired_pk.values()),
        packer_sets_added=len(sets), packers_added=len(placed),
        packers_added_by_kind=dict(Counter(pk["kind"] for pk in placed)),
        packer_steel_added_kg=round(sum(pk["volume"] for pk in placed) * STEEL_RHO, 2),
        support_steel_note="new supports are built with the Stage 3 builders (41x41 channel, M10 rods, posts) - "
                           "steel quantities follow the support count and type",
        note="superseded objects stay in the model, hidden (collection HYD_33_SUPERSEDED_REV7), and are not counted")
    Q8["stage3_3_changes"] = s33q
    Q8["quantity_delta_REV7_REV8"] = qdelta

    # ------------------------------------------------------------------ elements JSON
    meta = OrderedDict((k, v) for k, v in meta32.items() if k != "elements")
    meta["stage"] = 3.3
    meta["revision"] = "REV8"
    meta["revision_stage3_2"] = "REV7"
    meta["title"] = "Heating and cooling (hydronic) elements - Stage 3.3 (REV8)"
    meta["stage3_3_note"] = (
        "REV7 records are kept in their order (draw_order unchanged). Records superseded in Stage 3.3 carry "
        "'s33': {status: SUPERSEDED, ...} - their objects are hidden in collection HYD_33_SUPERSEDED_REV7 for the "
        "BEFORE / AFTER animation and are NOT part of the active model (see 'superseded_stage3_3'). Stage 3.3 "
        "elements (phase 33, rev REV8) are appended with draw_order after the last Stage 3.2 element and s33_step / "
        "s33_t of their correction step; supersedes = list of the replaced element IDs. The other members of the 35 "
        "REV7 pairs carry 's33' with their findings.")
    meta["active_elements"] = n_active8
    meta["superseded_stage3_3"] = OrderedDict(supports=list(retire), packer_sets=list(retired_pk),
                                              collection=COLL33["SUPERSEDED"])
    meta["phases"] = list(meta32["phases"]) + [OrderedDict(
        phase=33, name="Stage 3.3 corrections: final support coordination (rule H11)", first_draw_order=total32 + 1,
        elements=len(new_recs), last_draw_order=total32 + len(new_recs), draw_t=[1.0, 1.0])]
    nets = OrderedDict((k, list(v)) for k, v in meta32["networks"].items())
    for r in new_recs:
        nets.setdefault(r["network"], []).append(r["id"])
    meta["networks"] = nets
    new_of_old = {}
    for item in new_sups:
        for s_ in item["supersedes"]:
            new_of_old[s_] = item["id"]
    step_of_sid = {}
    for st in steps:
        for s_ in st["retire"] + ([st["keep"]] if st.get("keep") else []):
            step_of_sid[s_] = st
    elems = []
    for r in E32:
        if r["id"] in retire or r["id"] in retired_pk or r["id"] in fids_of_sid:
            r = OrderedDict(r)
            s33 = OrderedDict()
            if r["id"] in retire:
                st = step_of_sid.get(r["id"])
                s33.update(status="SUPERSEDED", superseded_in="REV8", reason=retire[r["id"]],
                           superseded_by=new_of_old.get(r["id"]) or (st.get("keep") if st else None),
                           action=act_of_step.get(st["step"]) if st else None, hidden_in=COLL33["SUPERSEDED"])
            elif r["id"] in retired_pk:
                sid = retired_pk[r["id"]]
                s33.update(status="SUPERSEDED", superseded_in="REV8",
                           reason="packer set of a superseded support" if sid in retire else
                           "packer set replaced (duplicate stand removed, new set centred on this support)",
                           superseded_by=set_of_sid[sid]["id"] if sid in set_of_sid and sid not in retire else
                           (set_of_sid[new_of_old[sid]]["id"] if new_of_old.get(sid) in set_of_sid else None),
                           support=sid, hidden_in=COLL33["SUPERSEDED"])
            else:
                st = step_of_sid.get(r["id"])
                s33.update(status="ACTIVE", role="kept" if st and st.get("keep") == r["id"] else "partner unchanged",
                           new_packer_set=set_of_sid[r["id"]]["id"] if r["id"] in set_of_sid else None)
            if r["id"] in fids_of_sid:
                s33["findings"] = fids_of_sid[r["id"]]
            r["s33"] = s33
        elems.append(r)
    meta["elements"] = elems + new_recs

    # ------------------------------------------------------------------ corrections JSON
    detect0 = max(fr["detect_order"] for fr in J32["findings"])
    findings_new = []
    for n, x in enumerate(f33, 1):
        p = x["p"]
        ea, eb = E[p["a"]], E[p["b"]]
        bb = [min(ea["bbox"][k], eb["bbox"][k]) for k in range(3)] + [max(ea["bbox"][k + 3], eb["bbox"][k + 3])
                                                                       for k in range(3)]
        st = x["step"]
        findings_new.append(OrderedDict(
            id=x["fid"], issue=x["issue"], detect_order=detect0 + n, rule="H11", element=p["a"], element_key=p["a_key"],
            type=ea["type"], level=ea["level"], wing=ea["wing"], network=ea.get("network"), clash="HARD", other=p["b"],
            other_kind="Pipe Support", other_type=eb["type"], measured=0.0, limit=0.0, unit="m",
            detail=f"saved meshes intersect (centre distance {p['centre_distance_m']} m); from "
                   f"{'S32-OBS-001' if p['duplicate'] else 'S32-OBS-002'}",
            point=S3.rnd([(bb[k] + bb[k + 3]) / 2 for k in range(3)], 3), bbox=S3.rnd(bb, 3), circle_rev0=None,
            circle_detected=S3.circle_2d(bb, ea["level"]), status=x["status"], detected_in="REV7", detected_stage=3.3,
            resolved_in="REV8" if x["status"] == "RESOLVED" else None,
            resolved_stage=3.3 if x["status"] == "RESOLVED" else None,
            actions=[act_of_step[st["step"]]] if st and st["step"] in act_of_step and x["status"] == "RESOLVED" else [],
            state_rev8=x["state8"], new_support=st["new"]["id"] if st and st.get("new") else None,
            note=(f"Stage 3.3: {actions[[a_['id'] for a_ in actions].index(act_of_step[st['step']])]['title']}"
                  if x["status"] == "RESOLVED" and st and st["step"] in act_of_step else
                  ("Stage 3.3 open: " + "; ".join(x["fail"]))[:600]),
            marker_rev0=None, marker_open_s33=x["marker_open"], marker_final=x["marker_final"]))
    issues = list(J32["issues"])
    for cat, (iid, ttl) in issue_def.items():
        xs = [x for x in f33 if x["issue"] == iid]
        if not xs:
            continue
        st_ = [x["status"] for x in xs]
        issues.append(OrderedDict(
            id=iid, rule="H11", rule_name=H11["name"], level=sorted({E[x["p"]["a"]]["level"] for x in xs},
                                                                    key=S3.lvl_rank),
            wing=sorted({E[x["p"]["a"]]["wing"] for x in xs}), subject="supports", findings=[x["fid"] for x in xs],
            introduced="REV5 (Stage 3 support placement)", introduced_stage=3.0,
            detected_by="Stage 3.2 support-vs-support check, rule H11 in Stage 3.3",
            status="UNRESOLVED" if "UNRESOLVED" in st_ else "RESOLVED", counts={s: st_.count(s) for s in sorted(set(st_))},
            title=f"{ttl}: {len(xs)} pair(s)",
            markers_open_s33=[x["marker_open"] for x in xs], markers_final_s33=[x["marker_final"] for x in xs]))
    findings = list(J32["findings"]) + findings_new
    st_all = Counter(fr["status"] for fr in findings)
    c32 = J32["counters"]
    obs_new = []
    for oid, o in obs32.items():
        o2 = OrderedDict(o)
        mine = [x for x in f33 if (x["p"]["duplicate"] if oid == "S32-OBS-001" else not x["p"]["duplicate"])]
        ok_all = all(x["status"] == "RESOLVED" for x in mine)
        o2["status_stage3_2"] = o["status"]
        o2["status"] = "CLOSED" if ok_all else "PARTLY CLOSED"
        o2["status_uk"] = "закрите (Stage 3.3)" if ok_all else "частково закрите (Stage 3.3)"
        o2["decision"] = "corrections approved by the client for Stage 3.3"
        o2["closed_by"] = OrderedDict(stage=3.3, revision="REV8", findings=[x["fid"] for x in mine],
                                      resolved=sum(1 for x in mine if x["status"] == "RESOLVED"),
                                      unresolved=sum(1 for x in mine if x["status"] != "RESOLVED"),
                                      actions=sorted({act_of_step[x["step"]["step"]] for x in mine
                                                      if x["step"] and x["step"]["step"] in act_of_step}))
        obs_new.append(o2)
    br7 = OrderedDict(J32["validation_rounds"][-1]["findings_by_rule"])
    br7["H11"] = len(f33)
    br8 = OrderedDict((k, 0) for k in br7)
    br8["H11"] = len(f33) - n_res
    pairs_tested = sum(v["checks"]["pairs_tested"] for v in sup_final.values())
    rounds33 = [
        OrderedDict(round=c32["validation_rounds"] + 1, revision="REV7", stage=3.3,
                    scope="H11 support vs support: the 35 Stage 3.2 pairs re-checked on the saved meshes (scoped)",
                    elements=total32, findings_total=len(f33), findings_by_rule=br7, clash_pairs_tested=len(pairs),
                    actions=len(actions), actions_by_kind=dict(Counter(a_["kind"] for a_ in actions)),
                    h7_strict_touched_runs=OrderedDict(runs=len(aff_runs), violations=len(h7_before["violations"]),
                                                       worst=h7_before["worst"]),
                    note="H1-H10 not re-executed on REV7 (Stage 3.2 result, inputs proven unchanged by checksums)"),
        OrderedDict(round=c32["validation_rounds"] + 2, revision="REV8", stage=3.3,
                    scope="scoped: the 35 pairs, every new / re-supported support and packer, every run touched "
                          "(H3 convention, 0.2 mm inset, H11 + 25 mm target, strict H7, H10, contacts, loads)",
                    elements=n_active8, findings_total=len(f33) - n_res, findings_by_rule=br8,
                    clash_pairs_tested=pairs_tested + pclash.get("candidate_pairs_tested", 0), actions=0,
                    actions_by_kind={},
                    h7_strict_touched_runs=OrderedDict(runs=len(aff_runs), violations=len(h7_after["violations"]),
                                                       worst=h7_after["worst"]),
                    load_path=OrderedDict(contacts=h10["contacts_after"], gaps_gt_1mm=h10["gaps_after"],
                                          max_gap_mm=h10["max_gap_after_mm"]),
                    note="unchanged part of the model proven identical by checksums (section integrity); full check "
                         "of every stage planned for Stage 07")]
    counters = OrderedDict(c32)
    counters.update(OrderedDict(
        validation_rounds=c32["validation_rounds"] + 2, final_revision="REV8", stage=3.3,
        issues_total=len(issues), new_findings=c32["new_findings"] + len(f33), new_findings_stage3_3=len(f33),
        new_resolved=c32["new_resolved"] + n_res, new_unresolved=c32["new_unresolved"] + len(f33) - n_res,
        findings_total=len(findings), findings_total_stage3_2=c32["findings_total"],
        resolved=st_all["RESOLVED"] + st_all["RESOLVED_PENDING_STRUCTURAL_APPROVAL"],
        resolved_pending_approval=st_all["RESOLVED_PENDING_STRUCTURAL_APPROVAL"], unresolved=st_all["UNRESOLVED"],
        status_counts=dict(sorted(st_all.items())), findings_final=len(f33) - n_res, findings_by_rule_final=br8,
        h11_findings_rev7=len(f33), h11_resolved=n_res, h11_unresolved=len(f33) - n_res,
        corrections_applied=c32["corrections_applied"] + len(actions), corrections_applied_stage3_3=len(actions),
        proposed_openings=c32["proposed_openings"], proposed_openings_approved=0, anchors_to_confirm=96,
        two_tier_rod_fixings_to_confirm=2 * tt_n,
        elements=n_active8, element_records=total32 + len(new_recs), elements_added_stage3_3=len(new_recs),
        elements_superseded_stage3_3=len(retire) + len(retired_pk),
        supports=len(sup_active8), hanger_rods=supq["hanger_rods"], support_packer_sets=len(pk_active8),
        support_packers=n_pk8, support_packer_steel_kg=steel8,
        observations_open=sum(1 for o in obs_new if o["status"] != "CLOSED"),
        observations_closed=c32.get("observations_closed", 0) + sum(1 for o in obs_new if o["status"] == "CLOSED"),
        h7_strict_touched_runs=len(aff_runs), h7_strict_violations_rev8=len(h7_after["violations"])))
    openings = J32["proposed_openings"]
    if openings.get("approved") != 0 or any(o.get("approved") for o in openings["register"]):
        raise RuntimeError("openings register shows an approval - not expected")

    # ------------------------------------------------------------------ integrity
    sc["HBC_Stage"] = STAGE
    after = {}

    def snap():
        after.update(snapshot33())
    restore_moved(moved)
    try:
        snap()
    finally:
        park_moved(moved)
    integ = S31.compare31(before, after, set(vis_prev))
    integ = OrderedDict((("objects_added_outside_stage3_3" if k == "objects_added_outside_stage3_1" else k), v)
                        for k, v in integ.items())
    moved_chk = OrderedDict()
    for name in moved:
        ob = bpy.data.objects[name]
        moved_chk[name] = OrderedDict(unchanged_except_collection=state_nc(ob) == nc_before[name],
                                      collections_before=moved[name],
                                      collections_after=sorted(c.name for c in ob.users_collection))
    integ["superseded_objects"] = len(moved)
    integ["superseded_unchanged_except_collection"] = all(v["unchanged_except_collection"] and
                                                         v["collections_after"] == [COLL33["SUPERSEDED"]]
                                                         for v in moved_chk.values())
    integ["superseded_detail"] = moved_chk
    integ["cameras_unchanged"] = all(before["cameras"].get(k) == after["cameras"].get(k) for k in before["cameras"])
    integ["baseline_digest"] = baseline
    integ["after_digest_with_superseded_restored"] = S31.snapshot_digest(after)
    integ["stage3_3_objects"] = len(own33_objects())
    integ["records_unchanged"] = records_digest(meta["elements"][:total32], drop=("s33",)) == rec_digest0
    integ["register_unchanged"] = hashlib.sha1(json.dumps([J32["findings"], J32["issues"],
                                                           J32["actions"]]).encode()).hexdigest() == reg_digest0
    integ["stage1_objects"] = len(bpy.data.collections[S3.STAGE1_ROOT].all_objects)
    integ["intact"] = bool(integ["intact"] and integ["records_unchanged"] and integ["register_unchanged"] and
                           integ["superseded_unchanged_except_collection"] and integ["cameras_unchanged"])
    integ["method"] = ("Stage 3.1 snapshot method (sha1 per object of mesh data, transform, parent, modifiers incl. the "
                       "proposed-opening Booleans, properties, collections, visibility; collections; text blocks; "
                       "materials; world; render; scene properties; cameras) taken before the run and after it with "
                       "the superseded objects temporarily returned to their collections - every object of every "
                       "earlier stage must be identical; the superseded objects are compared separately "
                       "(everything except the collection membership)")
    log(f"integrity: intact={integ['intact']} ({integ['objects_checked']} objects; superseded {len(moved)} unchanged "
        f"except collection {integ['superseded_unchanged_except_collection']}; records unchanged "
        f"{integ['records_unchanged']})")

    # ------------------------------------------------------------------ 7532 packers vs 1848 / 1849 objects
    c32n = {k: len(bpy.data.collections[S32.COLL32[k]].objects) if bpy.data.collections.get(S32.COLL32[k]) else 0
            for k in ("OPEN", "RESOLVED", "UNRESOLVED", "VIEW")}
    s32_objs = [ob for ob in bpy.data.objects if S32.is32(ob.get("HBC_Stage"))]
    s32_sets = sum(1 for ob in s32_objs if ob.name.startswith("HYD_S32_PackerSet_"))
    explain = OrderedDict(
        packers=n_pk7, packer_sets=len(pk_recs7), packer_set_objects=s32_sets,
        markers_red_rev6=c32n["OPEN"], markers_green_rev7=c32n["RESOLVED"], markers_unresolved=c32n["UNRESOLVED"],
        cameras=sum(1 for ob in s32_objs if ob.type == "CAMERA"), objects_total=len(s32_objs),
        mesh_objects=sum(1 for ob in s32_objs if ob.type == "MESH"),
        text="the 7532 packers are separate closed solids inside 1820 packer-set mesh objects (one object = one "
             "element record per support, ID suffix /Pnn per packer in data.items); with the 28 issue markers (14 red "
             "REV6 + 14 green REV7, one per level and wing) that makes 1848 mesh objects, plus 1 camera = 1849 objects")
    explain["consistent"] = (explain["packer_set_objects"] == explain["packer_sets"] and
                             explain["packer_set_objects"] + explain["markers_red_rev6"] + explain["markers_green_rev7"]
                             + explain["markers_unresolved"] == explain["mesh_objects"])

    # ------------------------------------------------------------------ outputs
    run = OrderedDict(date=time.strftime("%Y-%m-%d %H:%M"),
                      script=os.path.basename(__file__) if "__file__" in globals() else
                      "horizon_bc_stage3_3_support_coordination.py",
                      stage3_2_script=os.path.basename(mods["p32"]), stage3_2_script_sha1=mods["sha32"],
                      stage3_1_script=os.path.basename(mods["p31"]), stage3_1_script_sha1=mods["sha31"],
                      stage3_script=os.path.basename(mods["s3"]), stage3_script_sha1=mods["s3_sha"],
                      blender=bpy.app.version_string, input=os.path.basename(bpy.data.filepath),
                      rolled_back_previous_stage3_3=rolled, seconds=None)
    views = [{"camera": ob.name, "view": k, "mode": ob.get("HYD_view_mode", "-"),
              "file": re.sub(r"^HBC_S3[12]?_", "HBC_S33_", ob.get("HYD_render_file", "-") or "-")}
             for k, ob in collect_cams33().items()]
    J = OrderedDict((k, v) for k, v in J32.items())
    J["stage"] = 3.3
    J["title"] = "Heating and cooling (hydronic) design validation and corrections - Stage 3.3 final support coordination"
    J["run"] = run
    J["run_stage3_2"] = J32["run"]
    J["revisions"] = list(J32["revisions"]) + [OrderedDict(
        rev=8, label="REV8", stage=3.3, elements=n_active8,
        source="Stage 3.3: REV7 with S32-OBS-001 / S32-OBS-002 corrected (duplicate stands removed, two-tier trapezes, "
               "merged / moved roof stands, new packers); superseded REV7 objects hidden",
        elements_text=TXT33["elements"], quantities_text=TXT33["quantities"])]
    rules = OrderedDict((k, OrderedDict(v)) for k, v in J32["rules"].items())
    rules["H11"] = H11
    rules["H7_strict_stage3_3"] = H7S
    J["rules"] = rules
    J["rules_stage3_3"] = OrderedDict(
        corrections=OrderedDict(
            duplicate="identical stands closer than 0.05 m (S32 duplicate criterion): the later ID is superseded; the "
                      "remaining stand gets a new packer set (Stage 3.2 Designer, no shared cradle)",
            two_tier="lower tier = the Stage 3 trapeze of the E bundle rebuilt with S3.trapeze (vertex-identical to the "
                     "saved mesh); upper channel at the W tier height (Stage 3 channel formula), nut under it on each "
                     "rod, saddles of the W lanes; positions tried: lower tier, upper tier, mid",
            merge=f"single-post stands of one run segment and side closer than {MERGE_MAX} m: one physical stand - the "
                  "later ID is superseded, the earlier one (and its packers) kept",
            move=f"one Stage 3 single-post stand of the pair (never a header stand) moved along its own straight pipe "
                 f"in {MOVE_STEP * 1000:.0f} mm steps up to {MOVE_MAX} m (cost = shift) or to the other side of the pipe "
                 f"(cost {FLIP_COST} m + shift); rules: segment end clearance elbow radius + 0.15 m (Stage 3), "
                 f"{FORBID_VALVE * 1000:.0f} mm clear of valves / accessories / tees (Stage 3), arm fully under one "
                 f"straight pipe element (+{ARM_MARGIN * 1000:.0f} mm); first candidate passing every check is used"),
        acceptance=["saved mesh identical to the checked builder geometry (float32 storage, <= 10 um)",
                    "Stage 3 H3 vs structure (evaluated, incl. proposed openings) and active ductwork: no hard, no "
                    "containment, no soft (25 mm envelope)",
                    "Stage 3 H3 vs hydronic elements other than the carried runs: no hard, no soft",
                    f"exact mesh {INSET * 1000:.1f} mm inset vs everything incl. carried pipes, packers, zones: no overlap",
                    "H11: no intersection with any active support; design target >= 25 mm to any other support",
                    "strict H7 on every run touched: no span over the limit",
                    "H10 on the new support: every pipe contact closed (air <= 1 mm) by packers that pass the Stage 3.2 "
                    "acceptance (9/9 contact probes, no clash)"],
        scope="scoped validation (client instruction): 35 pairs + changed elements + touched runs; rest proven "
              "unchanged by checksums",
        assumptions=OrderedDict(rod_capacity_kN=S31.ROD_CAPACITY_KN, fixing_capacity_kN=S31.ANCHOR_CAPACITY_KN,
                                steel_density=STEEL_RHO, packer_insert_allowable_kPa=S32.INSERT_BEARING_KPA))
    J["validation_rounds"] = list(J32["validation_rounds"]) + rounds33
    J["counters"] = counters
    J["counters_stage3_2"] = c32
    J["issues"] = issues
    J["findings"] = findings
    J["actions"] = list(J32["actions"]) + actions
    J["proposed_openings"] = openings
    J["open_approvals"] = OrderedDict(
        proposed_openings=OrderedDict(count=openings["count"], approved=0, status=S31.STATUS_OPENINGS,
                                      status_uk=S31.STATUS_OPENINGS_UK,
                                      findings_pending=st_all["RESOLVED_PENDING_STRUCTURAL_APPROVAL"]),
        anchors=OrderedDict(J32["open_approvals"]["anchors"]),
        two_tier_rod_fixings=OrderedDict(
            count=2 * tt_n, item=f"M10 rods and soffit fixings of the {tt_n} Stage 3.3 two-tier trapezes (each rod "
                                 f"now carries both tiers)", status=STATUS_RODS, status_uk=STATUS_RODS_UK, confirmed=0,
            max_rod_load_kN=loads["max_rod_load_kN"]),
        stage3_2="packers add no fixing to the structure and no approval item",
        stage3_3="no structural modification; superseded supports are kept hidden for the record")
    J["observations"] = [o for o in J32["observations"] if o["id"] not in obs32] + obs_new
    ec = OrderedDict(J32["element_changes"])
    ec["stage3_3"] = OrderedDict(added=[r["id"] for r in new_recs], modified=[],
                                 superseded=list(retire) + list(retired_pk), removed=[],
                                 note="superseded elements keep their records (s33.status = SUPERSEDED) and objects "
                                      "(hidden collection HYD_33_SUPERSEDED_REV7); no element deleted")
    J["element_changes"] = ec
    qc = OrderedDict()
    for k, v in qdelta.items():
        old = J32["quantity_changes"]["summary"].get(k, {})
        qc[k] = OrderedDict(REV0=old.get("REV0"), REV5=old.get("REV5"), REV6=old.get("REV6"), REV7=v["REV7"],
                            REV8=v["REV8"], delta_REV7_REV8=v["delta"])
    J["quantity_changes"] = {"summary": qc}
    J["integrity"] = integ
    J["integrity_stage3_2"] = J32["integrity"]
    ad = OrderedDict(J32["animation_data"])
    ad["marker_collections"] = OrderedDict(list(ad["marker_collections"].items()) + [
        ("open_rev7_stage3_3", COLL33["OPEN"]), ("resolved_rev8_stage3_3", COLL33["RESOLVED"]),
        ("unresolved_rev8_stage3_3", COLL33["UNRESOLVED"])])
    ad["superseded_collection_stage3_3"] = COLL33["SUPERSEDED"]
    ad["default_visibility"] = OrderedDict((k, {"excluded": True}) for k in visibility)
    ad["status_counts"] = dict(sorted(st_all.items()))
    ad["findings_timeline"] = list(ad.get("findings_timeline", [])) + [
        {"round": r["round"], "revision": r["revision"], "stage": 3.3, "findings": r["findings_total"],
         "by_rule": r["findings_by_rule"]} for r in rounds33]
    seq = []
    for st in steps:
        if st["step"] not in act_of_step:
            continue
        xs = [x for x in f33 if x["step"] is st]
        before_objs = [E[s_]["object"] for s_ in st["retire"]] + [pkset_of[s_]["object"] for s_ in st["retire"]
                                                                  if s_ in pkset_of]
        if st["kind"] == "remove_duplicate" and st["keep"] in pkset_of:
            before_objs.append(pkset_of[st["keep"]]["object"])
        after_objs = []
        if st.get("new"):
            after_objs.append(st["new"]["object"])
        for s_ in ([st["new"]["id"]] if st.get("new") else []) + ([st["keep"]] if st.get("keep") else []):
            if s_ in set_of_sid:
                after_objs.append(set_of_sid[s_]["object"])
        bbs = [E[s_]["bbox"] for s_ in st["retire"]] + ([st["new"]["bb"]] if st.get("new") else [])
        if st.get("keep"):
            bbs.append(E[st["keep"]]["bbox"])
        fp = [(min(b[k] for b in bbs) + max(b[k + 3] for b in bbs)) / 2 for k in range(3)]
        seq.append(OrderedDict(
            step=st["step"], t=round(st["step"] / max(1, nsteps), 5), kind=st["kind"], action=act_of_step[st["step"]],
            level=E[(st["retire"] or [st.get("keep")])[0]]["level"], findings=[x["fid"] for x in xs],
            markers_open=[x["marker_open"] for x in xs], markers_final=[x["marker_final"] for x in xs],
            hide_objects=before_objs, show_objects=after_objs, focus_point=S3.rnd(fp),
            new_support=st["new"]["id"] if st.get("new") else None))
    ad["stage3_3"] = OrderedDict(
        note="after the Stage 3.2 sequence: show the REV7 H11 red markers (HYD_88, one per pair), then per step hide "
             "the superseded objects (hide_objects: kept in HYD_33_SUPERSEDED_REV7 - un-exclude it for the BEFORE "
             "state), draw the new support and packers (show_objects, draw_order / s33_step) and switch the marker to "
             "green (HYD_89); unresolved stay red (HYD_90)",
        sequence=seq, camera=cam.name if cam else None, draw_order_first=total32 + 1,
        counters_before=OrderedDict(intersecting_support_pairs=len(pairs), supports=len(sup_recs),
                                    packer_sets=len(pk_recs7), packers=n_pk7),
        counters_after=OrderedDict(intersecting_support_pairs=sum(1 for x in pairs_rev8 if x[1]),
                                   supports=len(sup_active8), packer_sets=len(pk_active8), packers=n_pk8,
                                   two_tier_trapezes=tt_n, moved_stands=mv_n, findings_final=counters["findings_final"],
                                   unresolved=counters["unresolved"]))
    ad["cameras"] = OrderedDict(list(ad.get("cameras", {}).items()) + ([("s33_twotier_L03", cam.name)] if cam else []))
    ad["renders"] = []
    J["animation_data"] = ad

    def tried_rows(it):
        return [OrderedDict(label=x["label"], shift_m=x["shift_m"], rod_tops=x["rod_tops"],
                            rod_tops_stage3=x["rod_tops_stage3"], h7_violations=x["h7_violations"],
                            h7_worst=x["h7_worst"], checks={k: v for k, v in x["checks"].items()}) for x in it["tried"]]
    J["stage3_3"] = OrderedDict(
        decision="client: correct S32-OBS-001 and S32-OBS-002 (Stage 3.3), pipes and structure unchanged, scoped checks",
        rev7_pairs=[OrderedDict(finding=x["fid"], a=x["p"]["a"], b=x["p"]["b"], category=x["p"]["cat"],
                                duplicate=x["p"]["duplicate"], centre_distance_m=x["p"]["centre_distance_m"],
                                rev7_intersecting=True, rev8_state=x["state8"], status=x["status"], fail=x["fail"])
                    for x in f33],
        h7_method_proof=h7_proof,
        two_tier=[OrderedDict(lower=it["lower"]["id"], upper=it["upper"]["id"], level=it["level"], wing=it["wing"],
                              rebuild_dev_m=[it["lower"]["rebuild_dev"], it["upper"]["rebuild_dev"]],
                              tier_spacing_m=round(it["upper"]["z"] - it["lower"]["z"], 4),
                              upper_tier_offset_m=round((it["upper"]["c"] - it["lower"]["c"]).dot(it["lower"]["t"]), 4),
                              tried=tried_rows(it), new=next((x["id"] for x in new_sups if x["kind"] == "two_tier" and
                                                              x["supersedes"][0] == it["lower"]["id"]), None))
                  for it in two_tiers],
        moves=[OrderedDict(pair=[m["pair"]["a"], m["pair"]["b"]], members=m["info"], candidates=m["candidates"],
                           passed_position_rules=m["passed_rules"], passed_h7=m["passed_h7"],
                           geometry_checked=m["geometry_checked"], rejections=m["rejections"],
                           chosen=OrderedDict((k, v) for k, v in (m["chosen"] or {}).items()
                                              if k in ("sid", "flip", "shift_m", "cost", "run", "s_before", "s_after",
                                                       "side")) or None,
                           checks=(m["chosen"] or {}).get("checks"))
               for m in moves],
        supports_final=sup_final, support_acceptance=sup_ok, kept_members_h11=h11_kept,
        h10=h10, packer_contacts=contacts, packer_clashes=pclash, h7_before=h7_before, h7_after=h7_after,
        h7_runs=aff_runs, loads=loads, detail_camera=cam_info, objects_explained=explain,
        packer_design=OrderedDict(packers=len(placed), sets=len(sets), unresolved=[
            OrderedDict(pipe=x["e"]["id"], support=x["se"]["id"], gap_mm=round(x["gap"] * 1000, 1), why=x["why"])
            for x in unres_d]))
    R = OrderedDict(run=run, counters=counters, pairs=pairs, f33=f33, steps=steps, two_tiers=two_tiers, moves=moves,
                    new_sups=new_sups, sets=sets, placed=placed, retire=retire, retired_pk=retired_pk, h10=h10,
                    contacts=contacts, pclash=pclash, sup_final=sup_final, sup_ok=sup_ok, pairs_rev8=pairs_rev8,
                    h11_kept=h11_kept, h7_proof=h7_proof, h7_before=h7_before, h7_after=h7_after, aff_runs=aff_runs,
                    loads=loads, integ=integ, explain=explain, markers=markers, visibility=visibility, views=views,
                    s33q=s33q, qdelta=qdelta, openings=openings, J=J, actions=actions, obs_new=obs_new,
                    unres_d=unres_d, cam_info=cam_info, before_counts=before["counts"], E=E, pkset_of=pkset_of)
    run["seconds"] = round(time.time() - t_start, 1)
    texts = OrderedDict()
    texts["elements"] = S3.elements_json(meta)
    texts["quantities"] = json.dumps(Q8, indent=1) + "\n"
    texts["corrections"] = json.dumps(J, indent=1, default=str) + "\n"
    texts["report"] = report33(R, s32_report)
    for k, body in texts.items():
        t = bpy.data.texts.get(TXT33[k]) or bpy.data.texts.new(TXT33[k])
        t.from_string(body)
    sc["HBC_Stage"] = STAGE
    sc["HBC_S33_Elements_Active"] = n_active8
    sc["HBC_S33_Element_Records"] = total32 + len(new_recs)
    sc["HBC_S33_Supports_Superseded"] = len(retire)
    sc["HBC_S33_Supports_Added"] = len(new_sups)
    sc["HBC_S33_H11_Findings"] = len(f33)
    sc["HBC_S33_Unresolved"] = counters["unresolved"]
    sc["HBC_S33_Baseline"] = baseline

    out = a["out"]
    if out is None and bpy.app.background:
        base = os.path.dirname(bpy.data.filepath) if bpy.data.filepath else os.getcwd()
        out = os.path.join(base, DEFAULT_OUT)
    base_dir = os.path.dirname(os.path.abspath(out)) if out else (os.path.dirname(bpy.data.filepath) or os.getcwd())
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base_dir, REPORT_DIR)
    if out:
        arch = os.path.join(rep_dir, ARCHIVE_DIR)
        os.makedirs(arch, exist_ok=True)
        for k in ("elements", "quantities", "corrections", "report"):          # Stage 3.2 versions (REV7) kept
            with open(os.path.join(arch, T32[k]), "w", encoding="utf-8") as fh:
                fh.write(bpy.data.texts[T32[k]].as_string())
        for k, body in texts.items():
            with open(os.path.join(base_dir, OUT_FILES[k]), "w", encoding="utf-8") as fh:
                fh.write(body)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(out))
        log(f"saved {out}")
    log(f"done in {time.time() - t_start:.1f} s: H11 pairs {len(f33)} -> resolved {n_res}; supports superseded "
        f"{len(retire)}, added {len(new_sups)}; packer sets superseded {len(retired_pk)}, added {len(sets)}; "
        f"unresolved (all findings) {counters['unresolved']}")
    return R


# =============================================================================
# 9. REPORT
# =============================================================================
def report33(R, s32_report):
    L = []
    w = L.append
    bar = "=" * 100
    sub = "-" * 100
    run, C, E = R["run"], R["counters"], R["E"]
    it_ = R["integ"]
    w(bar)
    w(" HORIZON BUSINESS CENTER - STAGE 3.3 - FINAL SUPPORT COORDINATION - VALIDATION REPORT")
    w(bar)
    w(" " + S3.DISCLAIMER)
    w(f" Script {run['script']} (uses {S32_SCRIPT} sha1 {run['stage3_2_script_sha1'][:12]}, {S31_SCRIPT} sha1 "
      f"{run['stage3_1_script_sha1'][:12]}, {S3_SCRIPT} sha1 {run['stage3_script_sha1'][:12]}) | Blender {run['blender']}")
    w(f" Input {run['input']} | {run['date']} | final revision REV8 | previous Stage 3.3 run rolled back: "
      f"{run['rolled_back_previous_stage3_3']} | baseline digest {it_['baseline_digest'][:16]}")
    w("")
    nres = C["h11_resolved"]
    w("1. SUMMARY")
    w(f"   S32-OBS-001 (duplicate stands) and S32-OBS-002 (intersecting supports): {len(R['f33'])} support pairs, recorded "
      f"as rule H11 findings S33-F-001..{len(R['f33']):03d}; resolved {nres}, unresolved {C['h11_unresolved']}.")
    q = R["s33q"]
    w(f"   Supports superseded {q['supports_superseded']} (kept hidden for BEFORE / AFTER), added {q['supports_added']}: "
      f"{q['two_tier_trapezes']} two-tier trapezes, {q['moved_stands']} moved roof stands; duplicates removed "
      f"{q['removed_duplicates']}, stands merged {q['merged_stands']}.")
    w(f"   Packer sets superseded {q['packer_sets_superseded']} ({q['packers_superseded']} packers), added "
      f"{q['packer_sets_added']} ({q['packers_added']} packers, {q['packer_steel_added_kg']} kg).")
    w(f"   Pipes, fittings, valves, equipment and the building structure are unchanged; no structural modification.")
    w(f"   REV8 checks (scoped): {sum(1 for x in R['pairs_rev8'] if x[1])} of the {len(R['pairs'])} pairs still "
      f"intersect; new supports passing every check {sum(1 for v in R['sup_ok'].values() if v['ok'])} of "
      f"{len(R['sup_ok'])}; strict H7 on {len(R['aff_runs'])} touched runs: REV7 {len(R['h7_before']['violations'])} / "
      f"REV8 {len(R['h7_after']['violations'])} spans over the limit; H10 on the new / re-supported supports: "
      f"{R['h10']['gaps_before']} gaps -> {R['h10']['gaps_after']}.")
    w(f"   Register REV0-REV8: {C['findings_total']} findings -> resolved {C['resolved']} (of which "
      f"{C['resolved_pending_approval']} pending structural approval of proposed openings), unresolved {C['unresolved']}.")
    w(f"   Earlier stages intact: {it_['intact']} ({it_['objects_checked']} objects, {it_['texts_checked']} text blocks, "
      f"{it_['materials_checked']} materials; superseded objects unchanged except their collection: "
      f"{it_['superseded_unchanged_except_collection']}).")
    w("")
    w("2. SCOPE AND METHOD (client instruction: scoped verification, full check of every stage at Stage 07)")
    w("   Checked: the 35 Stage 3.2 pairs, every new or re-supported support and packer against all neighbouring "
      "geometry, every run whose supports changed (spans, contacts, loads).")
    w("   Not re-executed: H1-H10 on the unchanged model - proven identical by checksums (section 9).")
    w("   Re-used algorithms (unmodified code of the earlier stages): S3.trapeze / S3.post_stand builders, Stage 3 "
      "Validator.inside, S32.lp_scan / air_iv / Designer / check_contacts /")
    w("   check_clashes, Stage 3.1 _air_to_steel ray scan, S31.object_state / compare31 / pipe_kg_m. New in Stage 3.3: "
      "rule H11 (= the Stage 3.2 support_overlaps criterion) and a record-based strict H7.")
    p = R["h7_proof"]
    w(f"   Strict H7 implementation proof: on REV5 it finds {p['found']} spans over the limit, matching "
      f"{p['matched']} of the {p['stage3_1_rev5_strict_findings']} Stage 3.1 REV5 strict findings (extra {p['extra']}).")
    w("")
    w("3. CRITERIA (never relaxed)")
    w(f"   H11: {H11['criterion']}.")
    w(f"        design target for new supports: {H11['design_target_stage3_3']}")
    w(f"   H7 strict: {H7S['criterion']}.")
    w("   H3 (Stage 3 convention) for each new support: hard body (rod tops / feet 4 mm back), containment, 25 mm "
      "envelope vs structure (incl. proposed openings) and ductwork; hard / soft vs hydronic")
    w("        elements other than the runs it carries. Additionally the exact mesh, every face 0.2 mm inside, must not "
      "touch anything (carried pipes, packers, reserved zones included).")
    w("   H10 and packer acceptance: Stage 3.2 rules unchanged (air <= 1 mm, 9/9 contact probes, no clash).")
    w("")
    w("4. THE 35 PAIRS AT REV7 AND THEIR CORRECTION")
    w(f"   {'finding':<10} {'support A':<18} {'support B':<18} {'category':<10} {'correction':<12} {'REV8':<34} status")
    for x in R["f33"]:
        st = x["step"]
        kind = st["kind"] if st else "-"
        w(f"   {x['fid']:<10} {x['p']['a']:<18} {x['p']['b']:<18} {x['p']['cat']:<10} {kind:<12} {x['state8'][:34]:<34} "
          f"{x['status']}")
        for f in x["fail"]:
            w(f"      ! {f[:180]}")
    w("")
    w("5. CORRECTIONS")
    w("   5.1 Duplicate stands (S32-OBS-001)")
    for st in R["steps"]:
        if st["kind"] == "remove_duplicate":
            ns = next((s for s in R["sets"] if s["support"] == st["keep"]), None)
            w(f"      {st['retire'][0]} superseded (identical to {st['keep']}, 10 mm apart); the Stage 3.2 cradle shared by "
              f"both -> superseded; new packer set {ns['id'] if ns else '-'} centred on {st['keep']}")
            if len(st["pairs"]) > 1:
                w(f"      also closes: " + ", ".join(f"{p['a']} / {p['b']}" for p in st["pairs"][1:]))
    w("   5.2 Coinciding trapezes -> two-tier trapezes (S32-OBS-002)")
    w(f"      {'level':<5} {'wing':<4} {'lower (E)':<18} {'upper (W)':<18} {'tiers m':<8} {'offset':<8} {'position':<20} "
      f"{'new':<18} rebuild dev")
    for it in R["two_tiers"]:
        ch = it["chosen"]
        new = next((x["id"] for x in R["new_sups"] if x["kind"] == "two_tier" and x["supersedes"][0] == it["lower"]["id"]),
                   "-")
        w(f"      {it['level']:<5} {it['wing']:<4} {it['lower']['id']:<18} {it['upper']['id']:<18} "
          f"{it['upper']['z'] - it['lower']['z']:<8.3f} {(it['upper']['c'] - it['lower']['c']).dot(it['lower']['t']):<+8.3f} "
          f"{(ch[2]['label'] if ch else 'NONE'):<20} {new:<18} {max(it['lower']['rebuild_dev'], it['upper']['rebuild_dev']):.1e}")
        for x in it["tried"]:
            if x is not (ch[2] if ch else None):
                bad = [k for k in ("h3_structure_hvac", "h3_hydronic_hard", "h3_hydronic_soft", "inset_hard", "h11",
                                   "support_clearance") if x["checks"][k]]
                w(f"         tried {x['label']}: rejected - " + ", ".join(f"{k} {x['checks'][k][:2]}" for k in bad) +
                  (f" H7 {x['h7_violations']}" if x["h7_violations"] else ""))
    w("      Lower tier: the Stage 3 trapeze of the E bundle (rebuilt with S3.trapeze, identical to the saved mesh); upper "
      "tier: 41x41 channel at the W bundle height (Stage 3 formula),")
    w("      nut under it on each rod, saddles of the W lanes. The upper tier's own rods are gone: both tiers hang on the "
      "two M10 rods of the lower trapeze (rod tops = slab / beam soffit).")
    w("   5.3 Roof stands (S32-OBS-002)")
    for st in R["steps"]:
        if st["kind"] == "merge":
            w(f"      merged: {st['keep']} kept, {st['retire'][0]} superseded (0.10 m apart on one straight pipe; "
              f"its packer set superseded)")
    for m in R["moves"]:
        ch = m["chosen"]
        pa, pb = m["pair"]["a"], m["pair"]["b"]
        if ch:
            new = next(x["id"] for x in R["new_sups"] if x["kind"] == "move" and x["supersedes"][0] == ch["sid"])
            w(f"      {pa} / {pb}: {ch['sid']} moved {ch['shift_m']:+.2f} m along {ch['run']}"
              f"{', other side of the pipe' if ch['flip'] else ''} -> {new} (candidate {m['geometry_checked']} of "
              f"{m['candidates']} geometry-checked; rejections {json.dumps(m['rejections'])})")
        else:
            w(f"      {pa} / {pb}: NO feasible position - {json.dumps(m['rejections'])}")
        for sid, inf in m["info"].items():
            if isinstance(inf, str):
                w(f"         {sid}: {inf}")
    w("")
    w("6. REV8 VALIDATION (saved meshes)")
    w(f"   {'new support':<18} {'type':<44} {'mesh=checked':<13} {'H3':<4} {'inset':<6} {'H11':<4} {'>=25mm':<7} "
      f"{'H10':<4} pk  result")
    for sid, v in R["sup_ok"].items():
        fin = R["sup_final"].get(sid)
        ch = fin["checks"] if fin else None
        typ = next((x["typ"] for x in R["new_sups"] if x["id"] == sid), E[sid]["type"] + " (kept, packers redesigned)"
                   if sid in E else "-")
        fl = lambda k: ("ok" if not ch[k] else str(len(ch[k]))) if ch else "-"
        h3 = "ok" if ch and not (ch["h3_structure_hvac"] or ch["h3_hydronic_hard"] or ch["h3_hydronic_soft"]) else \
            ("-" if not ch else "X")
        w(f"   {sid:<18} {typ[:44]:<44} {str(v['saved_mesh']):<13} {h3:<4} {fl('inset_hard'):<6} {fl('h11'):<4} "
          f"{fl('support_clearance'):<7} {'ok' if v['h10'] else 'X':<4} {'ok' if v['packers'] else 'X':<3} "
          f"{'PASS' if v['ok'] else 'FAIL'}")
    w(f"   The 35 pairs at REV8: {sum(1 for x in R['pairs_rev8'] if x[1])} intersecting; kept members of the pairs vs "
      f"every active support (H11): {sum(1 for v in R['h11_kept'].values() if v)} intersecting.")
    h = R["h10"]
    w(f"   H10 (Stage 3.1 algorithm, interval form) on {h['supports']} new / re-supported supports: before packers "
      f"{h['contacts_before']} contacts, {h['gaps_before']} gaps > 1 mm (max {h['max_gap_before_mm']} mm);")
    w(f"      after: {h['contacts_after']} contacts, {h['gaps_after']} gaps > 1 mm; residual air <= 1 mm at "
      f"{h['residual_le_1mm']} (max {h['max_residual_mm']} mm); unmodified Stage 3.1 ray scan {h['cross_check_gaps']} "
      f"gaps, disagreeing pairs {h['cross_check_disagreeing']}.")
    w(f"   Packer contacts: {R['contacts']['summary']}.")
    w(f"   Packer clashes: {R['pclash']['summary']}.")
    hb, ha = R["h7_before"], R["h7_after"]
    w(f"   Strict H7 on the {len(R['aff_runs'])} runs touched: REV7 {hb['spans']} spans, {len(hb['violations'])} over the "
      f"limit, worst {json.dumps(hb['worst'])}")
    w(f"                                     REV8 {ha['spans']} spans, {len(ha['violations'])} over the limit, worst "
      f"{json.dumps(ha['worst'])}")
    for v in ha["violations"][:20]:
        w(f"      ! {v['run']} {v['from']} -> {v['to']}: {v['L']} m > {v['limit']} m")
    lo = R["loads"]
    w("   Load transfer:")
    w(f"      two-tier rods: max {lo['max_rod_load_kN']:.3f} kN per rod (rod {lo['rod_capacity_kN']} kN, soffit fixing "
      f"{lo['fixing_capacity_kN_assumed']} kN assumed - Stage 3.1 values); over capacity {lo['two_tier_over_capacity']}")
    for x in lo["two_tier"][:4]:
        w(f"         e.g. {x['support']}: pipes {x['pipe_load_kN']:.3f} kN ({len(x['lanes'])} lanes), steel (solid model) "
          f"{x['self_weight_kN_solid_model']:.3f} kN -> {x['rod_load_kN']:.3f} kN per rod; REV7 pipe load on the two "
          f"trapezes {x['rev7_pipe_load_two_trapezes_kN']:.3f} kN on 4 rods")
    w(f"      moved stands: max {lo['max_moved_stand_load_kN']:.3f} kN; Stage 3 single-post stands carry up to "
      f"{lo['single_post_stands_rev7_max_kN']:.3f} kN ({lo['single_post_stands_checked']} stands) - within the "
      f"existing range: {lo['moved_within_stage3_range']}")
    for x in lo["moved_stands"]:
        w(f"         {x['support']} (was {x['replaces']}): tributary {x['tributary_rev7_m']} -> {x['tributary_rev8_m']} m, "
          f"{x['load_rev7_kN']:.3f} -> {x['load_rev8_kN']:.3f} kN")
    w(f"      packers: max insulation bearing {lo['packers_max_insulation_kPa']} kPa (assumed allowable "
      f"{lo['packers_insulation_allowable_kPa_assumed']:.0f} kPa), over {lo['packers_over_allowable']}")
    w("")
    w("7. QUANTITIES REV7 -> REV8")
    for k, v in R["qdelta"].items():
        w(f"   {k:<40} {str(v['REV7']):>10} -> {str(v['REV8']):>10}   ({v['delta'] if v['delta'] is not None else '-'})")
    w(f"   support types superseded: {json.dumps(q['supports_superseded_by_type'])}")
    w(f"   support types added: {json.dumps(q['supports_added_by_type'])}; hanger rods {q['hanger_rods_delta']:+d}; "
      f"upper-tier nuts +{q['upper_tier_nuts_added']}")
    w("")
    x = R["explain"]
    w("8. CLARIFICATION - 7 532 PACKERS vs 1 848 ADDED OBJECTS (Stage 3.2)")
    w(f"   Stage 3.2 created one mesh OBJECT per support - a packer set - holding all packers of that support as separate "
      f"closed solids: {x['packer_set_objects']} packer-set objects")
    w(f"   ({x['packer_sets']} element records 'Support Packer Set'; each packer = one item of data.items with its own "
      f"ID <set>/Pnn) contain {x['packers']} packers.")
    w(f"   Issue markers: {x['markers_red_rev6']} red (REV6) + {x['markers_green_rev7']} green (REV7) + "
      f"{x['markers_unresolved']} unresolved = one marker per level and wing (L01-L06, RF x W/E).")
    w(f"   {x['packer_set_objects']} + {x['markers_red_rev6'] + x['markers_green_rev7'] + x['markers_unresolved']} = "
      f"{x['mesh_objects']} mesh objects; + {x['cameras']} camera = {x['objects_total']} objects. Consistent: "
      f"{x['consistent']}.")
    w("   So: 7 532 = physical packers (quantities, steel kg); 1 820 = packer sets (objects / element records); "
      "1 848 = mesh objects added (sets + markers); 1 849 incl. the detail camera.")
    w("")
    w("9. INTEGRITY (checksums - the unchanged model)")
    w(f"   {it_['method']}")
    w(f"   objects checked {it_['objects_checked']}: modified {len(it_['objects_modified'])}, missing "
      f"{len(it_['objects_missing'])}, added outside Stage 3.3 {len(it_['objects_added_outside_stage3_3'])}; collections "
      f"changed {len(it_['collections_changed'])}; texts changed {len(it_['texts_changed'])}; materials changed "
      f"{len(it_['materials_changed'])} / added {len(it_['materials_added'])}; cameras unchanged {it_['cameras_unchanged']}")
    w(f"   world changed {it_['world_changed']}; render settings changed {it_['render_settings_changed']}; scene props "
      f"changed {it_['scene_props_changed']}; duplicate names {len(it_['duplicate_names'])}")
    w(f"   superseded objects {it_['superseded_objects']}: unchanged except the collection "
      f"{it_['superseded_unchanged_except_collection']} (all now only in {COLL33['SUPERSEDED']}, excluded)")
    w(f"   REV7 element records unchanged (apart from the added key 's33'): {it_['records_unchanged']}; findings / "
      f"issues / actions REV0-REV7 unchanged: {it_['register_unchanged']}")
    w(f"   baseline digest {it_['baseline_digest']} | after (superseded restored) "
      f"{it_['after_digest_with_superseded_restored']} | Stage 3.3 objects {it_['stage3_3_objects']}")
    w(f"   INTACT: {it_['intact']}")
    w("")
    w("10. HISTORY AND ANIMATION DATA")
    w("   Revisions REV0-REV7 and their findings, actions, markers and reports are kept unchanged (appendix A); REV8 "
      "added. Superseded supports and packer sets stay in the file, hidden")
    w(f"   ({COLL33['SUPERSEDED']}), with their records marked s33.status = SUPERSEDED; animation_data.stage3_3.sequence "
      f"gives per step the objects to hide / show, markers and focus point.")
    w(f"   Markers (one per pair): {COLL33['OPEN']} {R['markers']['open']} red, {COLL33['RESOLVED']} "
      f"{R['markers']['resolved']} green, {COLL33['UNRESOLVED']} {R['markers']['unresolved']}. Every marker collection "
      f"of every stage and the superseded collection are excluded by default:")
    for k, v in R["visibility"].items():
        w(f"      {k:<40} excluded: {v['before']} -> {v['after']}")
    w("")
    w("11. OPEN APPROVALS AND UNRESOLVED ITEMS")
    oa = R["J"]["open_approvals"]
    w(f"   - {oa['proposed_openings']['count']} proposed openings: {oa['proposed_openings']['status']} "
      f"({oa['proposed_openings']['status_uk']}); approved {oa['proposed_openings']['approved']}; "
      f"{oa['proposed_openings']['findings_pending']} findings resolved pending this approval.")
    w(f"   - {oa['anchors']['count']} M10 anchors of the Stage 3.1 beam-mounted hangers: {oa['anchors']['status']} "
      f"({oa['anchors']['status_uk']}).")
    w(f"   - {oa['two_tier_rod_fixings']['count']} rods / soffit fixings of the two-tier trapezes: "
      f"{oa['two_tier_rod_fixings']['status']} ({oa['two_tier_rod_fixings']['status_uk']}); max "
      f"{oa['two_tier_rod_fixings']['max_rod_load_kN']:.3f} kN per rod.")
    un = [x for x in R["f33"] if x["status"] != "RESOLVED"]
    w(f"   - Unresolved Stage 3.3 findings: {len(un)}" + ("" if not un else ": " + ", ".join(x["fid"] for x in un)))
    for o in R["obs_new"]:
        w(f"   - {o['id']}: {o['status']} ({o['status_uk']}) - {o['closed_by']['resolved']} resolved, "
          f"{o['closed_by']['unresolved']} unresolved")
    w("   - Structural modifications proposed by Stage 3.3: none.")
    w("")
    w("12. VIEWS AND LOCAL RENDERS (not rendered in this run)")
    for v in R["views"]:
        w(f"   {v['camera']:<52} view '{v['view']}' ({v['mode']}) -> {v['file']}")
    w("   Render locally without rebuilding (markers and superseded supports hidden):")
    w(f"     blender -b {DEFAULT_OUT} -P horizon_bc_stage3_3_support_coordination.py -- --render-only")
    w("     optional: --samples 128 --res 3840x2160 --views s33_twotier_L03,floor_L03   (--dry-run lists visibility only)")
    w("")
    w("13. ASSUMPTIONS AND LIMITATIONS")
    w("   - Demonstration model generated by an AI-assisted script; supports are schematic (LOD 300) Stage 3 builder "
      "geometry: solid 41x41 channel / post boxes, 6-sided M10 rods and nuts.")
    w("   - Two-tier trapeze: the upper channel is modelled with the rods passing through it (solid channel, as the "
      "Stage 3 two-tier hangers); a real channel has holes / clamps - fixing detail in the support submittal.")
    w(f"   - Rod and fixing capacities are the Stage 3.1 indicative values ({S31.ROD_CAPACITY_KN} kN rod, "
      f"{S31.ANCHOR_CAPACITY_KN} kN fixing); loads are unfactored dead loads (pipe + water + insulation) over")
    w("     half the adjacent spans; no seismic, thermal-movement, guide / anchor or dynamic loads; steel self weight "
      "from the solid model (upper bound).")
    w("   - Moved roof stands keep the Stage 3 stand type and base (roof finish); their tributary loads are compared "
      "with the Stage 3 range, not with a manufacturer capacity.")
    w("   - Validation scoped to the 35 pairs and the changed elements as instructed; the unchanged model is proven "
      "identical by checksums, the full re-check of every stage is planned for Stage 07.")
    w("   - Plumbing, fire protection and electrical systems are NOT modelled (reserved zones only) - next stages.")
    w(bar)
    w("")
    w("APPENDIX A - STAGE 3.2 VALIDATION REPORT (historical, REV0-REV7, unchanged)")
    w(sub)
    return "\n".join(L) + "\n" + s32_report


if __name__ == "__main__":
    main()
