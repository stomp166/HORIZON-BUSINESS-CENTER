"""
HORIZON BUSINESS CENTER - STAGE 3.1 - HEATING & COOLING FINAL CORRECTIONS
=========================================================================
AI-assisted engineering demonstration model - NOT a construction design.

Continues the Stage 3 model (HORIZON_BC_STAGE_03.blend). Nothing of Stage 1,
Stage 2 / 2.1 or Stage 3 is edited: objects, meshes, materials, cameras, element
IDs, text blocks and the REV0-REV5 correction history stay exactly as they are.
Everything added here is tagged HBC_Stage = 3.1, lives in the HYD_31_* and
HYD_95..97 collections and in the HBC_S31_* text blocks.

What the stage does
-------------------
1. Reproduces the Stage 3 revision loop REV0 -> REV5 with the unmodified Stage 3
   script (loaded as a module) and proves that it matches the saved model
   (element IDs, paths, draw order, validation rounds, quantities, proposed
   openings). Without an exact reproduction nothing is changed.
2. Re-checks rule H7 (support spacing) strictly. The Stage 3 span check accepted
   spans up to criterion + 0.05 m (an undocumented tolerance in
   Validator.span_check); Stage 3.1 applies the criterion as written
   (1.8 m for <= DN20 etc.). All other criteria are unchanged.
3. Corrects every strict H7 finding with an additional beam-mounted clevis
   hanger set (one M10 rod per pipe, 60x60x6 fixing plate, post-installed M10
   anchor into the soffit of the grid-line beam) - no structural change.
   A position is accepted only if: the clevis sits on straight pipe (clear of
   elbows, tees, valves, reducers), the first surface above every rod is the
   horizontal soffit of a beam, the anchor is >= 100 mm from a free beam edge
   (>= 50 mm from a beam end framing into a column), the fixing plate bears on a
   flat soffit, the rod length is 0.05-1.20 m, both new sub-spans meet the
   criterion, and the hanger clears structure, ductwork, other hydronic elements,
   existing supports and reserved zones (hard and 25 mm soft clearance). If no
   position qualifies the finding stays UNRESOLVED with the reasons.
4. REV6 = REV5 + hangers; all Stage 3 rules H1-H9 are re-run (H7 strict) plus the
   Stage 3.1 checks (new hanger vs existing supports, clevis vs neighbouring
   lanes, object-level re-check of the created Blender meshes).
   Independent geometric check of the support load path on the saved meshes
   (air gap between insulation and support steel at every trapeze, bracket and
   stand). It is not a Stage 3 rule; gaps are reported as an OPEN observation
   (S31-OBS-001) with a proposed correction - existing elements are not changed.
5. Writes updated reports (validation report, corrections, quantities, elements),
   red / green issue markers in their own collections (hidden by default for
   clean renders), and a detail camera. The 28 proposed openings of Stage 3
   stay PROPOSED - REQUIRE STRUCTURAL ENGINEER APPROVAL (not approved).

Run (Blender 5.3.1):
    blender -b HORIZON_BC_STAGE_03.blend -P horizon_bc_stage3_1_heating_cooling_corrections.py
    blender -b -P horizon_bc_stage3_1_heating_cooling_corrections.py -- --in HORIZON_BC_STAGE_03.blend
            [--out HORIZON_BC_STAGE_03_1.blend] [--reports <dir>] [--s3 <path of the Stage 3 script>]
The Stage 3 script (horizon_bc_stage3_heating_cooling.py) must be next to this
script, next to the .blend or given with --s3. Re-running on a Stage 3.1 file rolls
the previous Stage 3.1 run back first and rebuilds it identically.
This script never renders while building. Local renders (no rebuild, the .blend
is not modified), all issue markers hidden:
    blender -b HORIZON_BC_STAGE_03_1.blend -P horizon_bc_stage3_1_heating_cooling_corrections.py -- --render-only
            [--samples N] [--res 1920x1080] [--views building,floor_L03,s31_hanger_L03,...] [--dry-run]
"""

import bpy
import math
import json
import os
import re
import sys
import time
import hashlib
import inspect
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
STAGE = 3.1
S3_SCRIPT = "horizon_bc_stage3_heating_cooling.py"
DEFAULT_IN = "HORIZON_BC_STAGE_03.blend"
DEFAULT_OUT = "HORIZON_BC_STAGE_03_1.blend"
REPORT_DIR = "HBC_Stage3_1_Reports"
ARCHIVE_DIR = "Stage3_REV5_archive"
LOG = "[S31]"

TXT31 = OrderedDict([
    ("elements", "HBC_S31_HeatingCooling_Elements.json"),
    ("quantities", "HBC_S31_HeatingCooling_Quantities.json"),
    ("corrections", "HBC_S31_HeatingCooling_Corrections.json"),
    ("report", "HBC_S31_HeatingCooling_ValidationReport.txt"),
])
OUT_FILES = OrderedDict([                # updated deliverables on disk (same names as Stage 3)
    ("elements", "HBC_HeatingCooling_Elements.json"),
    ("quantities", "HBC_HeatingCooling_Quantities.json"),
    ("corrections", "HBC_HeatingCooling_Corrections.json"),
    ("report", "HBC_HeatingCooling_ValidationReport.txt"),
])
COLL31 = OrderedDict([
    ("ROOT", "HYD_31_STAGE3_1_CORRECTIONS"),
    ("VIEW", "HYD_31_VIEWS"),
    ("OPEN", "HYD_95_S31_ISSUES_OPEN_REV5"),
    ("RESOLVED", "HYD_96_S31_ISSUES_RESOLVED_REV6"),
    ("UNRESOLVED", "HYD_97_S31_ISSUES_UNRESOLVED_REV6"),
])
HANGER_COLL = "HYD_31_{code}_BEAM_HANGERS"
HVAC_MARKER_PREFIX = ("HVAC_90_", "HVAC_91_", "HVAC_92_")     # Stage 2 / 2.1 clash and issue markers
STATUS_OPENINGS = "PROPOSED - REQUIRES STRUCTURAL ENGINEER APPROVAL"
STATUS_OPENINGS_UK = "потребує погодження конструктора"

# rule H7 and hanger search
S3_H7_TOL = 0.05            # tolerance found in Stage 3 Validator.span_check ("b - a > lim + 0.05")
H7_TOL = 0.0                # Stage 3.1: criterion applied as written
CAND_STEP = 0.01            # candidate spacing along the pipe (m)
CAND_END_MARGIN = 0.20      # clear of the existing supports at the span ends (m)
NODE_MARGIN = 0.05          # clevis band clear of elbows, tees, valves, reducers, caps (m)
BAND_HALF = 0.016           # clevis band half width along the pipe (m)
ANCHOR_EDGE_MIN = 0.10      # anchor axis to a free beam edge (m)
ANCHOR_END_MIN = 0.05       # anchor axis to a beam end framing into a column (monolithic joint) (m)
ROD_MIN, ROD_MAX = 0.05, 1.20
ROD_R = 0.005               # M10 threaded rod
PLATE_HALF, PLATE_T = 0.03, 0.006
NUT_R, NUT_H = 0.009, 0.008
MAX_ROUNDS_31 = 4           # REV6 attempts (a candidate that causes a new finding is rejected)
ROD_CAPACITY_KN = 1.9       # indicative safe working load of an M10 rod, grade 4.6 / galvanised (manufacturer tables)
ANCHOR_CAPACITY_KN = 1.0    # indicative design load of an M10 post-installed anchor in cracked C30/37, small edge distance
STEEL_RHO, INSUL_RHO = 7850.0, 60.0
HANGER_TYPE = "Clevis Hanger Set, beam-mounted (1 x M10 rod per pipe)"

S3 = None                   # the Stage 3 module (loaded at run time)


def log(msg):
    print(f"{LOG} {msg}", flush=True)


# =============================================================================
# 1. STAGE 3 MODULE
# =============================================================================
def script_dir():
    f = globals().get("__file__")
    if f and os.path.isfile(f):
        return os.path.dirname(os.path.abspath(f))
    return None


def load_stage3(hint=None):
    cands = []
    if hint:
        cands.append(os.path.abspath(hint))
    for d in (script_dir(), os.path.dirname(bpy.data.filepath) if bpy.data.filepath else None, os.getcwd()):
        if d:
            cands.append(os.path.join(d, S3_SCRIPT))
    for p in cands:
        if os.path.isfile(p):
            spec = importlib.util.spec_from_file_location("hbc_stage3", p)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)          # __name__ != "__main__": the Stage 3 build does not run
            with open(p, "rb") as fh:
                sha = hashlib.sha1(fh.read()).hexdigest()
            return mod, p, sha
    raise RuntimeError(f"{S3_SCRIPT} not found (looked in: {', '.join(cands)}); pass --s3 <path>")


def material_lookup():
    """Stage 3 material table WITHOUT touching the materials (lookup by name only)."""
    orig = S3.make_material
    S3.make_material = lambda name, *a, **k: bpy.data.materials.get(name)
    try:
        M = S3.build_materials()
    finally:
        S3.make_material = orig
    return M


def is31(v):
    return isinstance(v, (int, float)) and abs(float(v) - STAGE) < 1e-6


# =============================================================================
# 2. ROLLBACK (re-run safety) AND COLLECTIONS
# =============================================================================
def coll31_names():
    names = set(COLL31.values())
    root = bpy.data.collections.get(COLL31["ROOT"])
    if root:
        names |= {c.name for c in root.children_recursive}
    names |= {c.name for c in bpy.data.collections if re.match(r"^HYD_31_L\d\d_BEAM_HANGERS$", c.name)}
    return names


def own31_objects():
    names = {ob.name for ob in bpy.data.objects if is31(ob.get("HBC_Stage"))}
    for cn in coll31_names():
        c = bpy.data.collections.get(cn)
        if c:
            names |= {ob.name for ob in c.all_objects}
    return names


def rollback31():
    """Remove a previous Stage 3.1 run completely and restore what it changed
    (marker collection visibility, scene HBC_Stage)."""
    sc = bpy.context.scene
    found = False
    obs_ = [bpy.data.objects[n] for n in sorted(own31_objects())]
    data = [ob.data for ob in obs_ if ob.data is not None]
    if obs_:
        bpy.data.batch_remove(obs_)
        found = True
    for cn in sorted(coll31_names()):
        c = bpy.data.collections.get(cn)
        if c:
            bpy.data.collections.remove(c)
            found = True
    for t in [t for t in bpy.data.texts if t.name.startswith("HBC_S31_")]:
        bpy.data.texts.remove(t)
        found = True
    orphans = {d.name: d for d in data if d.users == 0}
    for store in (bpy.data.meshes, bpy.data.cameras):
        for d in store:
            if d.users == 0 and d.name.startswith(("HYD_S31_", "CAM_HYD_S31_")):
                orphans[d.name] = d
    if orphans:
        bpy.data.batch_remove(list(orphans.values()))
    prev = sc.get("HBC_S31_prev_visibility")
    if prev:
        for name, state in json.loads(prev).items():
            lc = S3.find_lc(bpy.context.view_layer.layer_collection, name)
            if lc is not None:
                lc.exclude = bool(state)
        found = True
    if "HBC_S31_prev_stage" in sc:
        sc["HBC_Stage"] = sc["HBC_S31_prev_stage"]
        found = True
    for k in [k for k in sc.keys() if k.startswith("HBC_S31_")]:
        del sc[k]
    return found


def marker_collections():
    """Every red / green issue-marker collection of the earlier stages."""
    out = [S3.COLL[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED")]
    hv = bpy.data.collections.get(S3.HVAC_ROOT)
    if hv:
        out += sorted(c.name for c in hv.children_recursive if c.name.startswith(HVAC_MARKER_PREFIX))
    return [n for n in out if bpy.data.collections.get(n)]


def build_collections31(levels):
    root = bpy.data.collections[S3.ROOT]
    C = {}
    C["ROOT"] = S3.coll_get(COLL31["ROOT"], root)
    for code in levels:
        C[("HANG", code)] = S3.coll_get(HANGER_COLL.format(code=code), C["ROOT"])
    C["VIEW"] = S3.coll_get(COLL31["VIEW"], C["ROOT"])
    for k in ("OPEN", "RESOLVED", "UNRESOLVED"):
        C[k] = S3.coll_get(COLL31[k], root)
    return C


def make_object31(name, geo, mats, coll, props=None):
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


# =============================================================================
# 3. FULL-STATE SNAPSHOT (integrity of every earlier stage)
# =============================================================================
SKIP_RNA = {"rna_type", "name_full", "session_uid", "users", "is_evaluated", "original", "tag", "is_runtime_data",
            "is_missing", "is_library_indirect", "is_embedded_data", "use_extra_user", "is_editmode", "id_type",
            "library_weak_reference", "asset_data", "preview", "filepath", "is_dirty"}


def rna_dump(idb):
    out = []
    if idb is None:
        return out
    for p in idb.bl_rna.properties:
        if p.identifier in SKIP_RNA or p.type not in ("BOOLEAN", "INT", "FLOAT", "STRING", "ENUM"):
            continue
        try:
            v = getattr(idb, p.identifier)
        except Exception:
            continue
        if isinstance(v, float):
            v = round(v, 5)
        elif isinstance(v, set):
            v = sorted(v)
        elif hasattr(v, "__len__") and not isinstance(v, str):
            v = [round(x, 5) if isinstance(x, float) else x for x in v]
        out.append((p.identifier, repr(v)))
    return out


def node_tree_dump(nt):
    if nt is None:
        return None
    nodes = []
    for n in sorted(nt.nodes, key=lambda x: x.name):
        ins = []
        for s in n.inputs:
            dv = getattr(s, "default_value", None)
            if dv is not None and hasattr(dv, "__len__") and not isinstance(dv, str):
                dv = [round(x, 5) for x in dv]
            elif isinstance(dv, float):
                dv = round(dv, 5)
            ins.append((s.identifier, repr(dv)))
        nodes.append((n.name, n.bl_idname, n.label, n.mute, ins, [round(c, 2) for c in n.location]))
    links = sorted((l.from_node.name, l.from_socket.identifier, l.to_node.name, l.to_socket.identifier) for l in nt.links)
    return [nodes, links]


def mesh_digest(me, cache):
    if me.name in cache:
        return cache[me.name]
    h = hashlib.sha1()
    nv, nl, npl = len(me.vertices), len(me.loops), len(me.polygons)
    if np is not None:
        co = np.empty(nv * 3, dtype=np.float32)
        me.vertices.foreach_get("co", co)
        h.update(np.round(co.astype(np.float64) * 1e4).astype(np.int64).tobytes())
        for coll, attr, n, dt in ((me.loops, "vertex_index", nl, np.int32), (me.polygons, "loop_total", npl, np.int32),
                                  (me.polygons, "material_index", npl, np.int32), (me.polygons, "use_smooth", npl, bool)):
            a = np.empty(n, dtype=dt)
            coll.foreach_get(attr, a)
            h.update(a.tobytes())
    else:
        co = [0.0] * (nv * 3)
        me.vertices.foreach_get("co", co)
        h.update(repr([round(c, 4) for c in co]).encode())
        lv = [0] * nl
        me.loops.foreach_get("vertex_index", lv)
        h.update(repr(lv).encode())
    h.update(repr([m.name if m else "" for m in me.materials]).encode())
    cache[me.name] = h.hexdigest()
    return cache[me.name]


def object_state(ob, cache):
    if ob.type == "MESH":
        dd = mesh_digest(ob.data, cache)
    elif ob.data is not None:
        dd = hashlib.sha1(repr(rna_dump(ob.data)).encode()).hexdigest()
    else:
        dd = None
    mods = []
    for m in ob.modifiers:
        e = [m.name, m.type, m.show_viewport, m.show_render]
        if m.type == "BOOLEAN":
            e += [m.operation, m.solver, m.use_self, m.object.name if m.object else None]
        mods.append(e)
    props = {k: str(ob[k]) for k in ob.keys() if not k.startswith("_")}
    # own transform (matrix_basis + parent inverse), not matrix_world: Blender does not keep the evaluated
    # matrix_world of objects in excluded collections (identity after loading), which is not a change
    st = [ob.type, ob.data.name if ob.data else None, dd, [round(c, 5) for r in ob.matrix_basis for c in r],
          [round(c, 5) for r in ob.matrix_parent_inverse for c in r], ob.rotation_mode,
          [(c.type, c.name, c.mute) for c in ob.constraints],
          ob.parent.name if ob.parent else None, props, sorted(c.name for c in ob.users_collection),
          ob.hide_render, ob.hide_viewport, ob.hide_select, ob.display_type, mods]
    return hashlib.sha1(json.dumps(st, sort_keys=True, default=str).encode()).hexdigest()


def snapshot31():
    """Digest of everything that exists before Stage 3.1: objects (mesh data, placement, modifiers incl.
    the proposed-opening Booleans, custom properties, collections, visibility, camera / light data),
    collections (content, children, view-layer flags), text blocks, materials (node trees), world,
    render settings, scene properties and scene camera."""
    t0 = time.time()
    own = own31_objects()
    own_c = coll31_names()
    cache = {}
    objs = {ob.name: object_state(ob, cache) for ob in bpy.data.objects if ob.name not in own}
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
             if not t.name.startswith("HBC_S31_")}
    mats = {m.name: hashlib.sha1(json.dumps([rna_dump(m), node_tree_dump(m.node_tree) if m.use_nodes else None],
                                            default=str).encode()).hexdigest() for m in bpy.data.materials}
    world = None
    if sc.world:
        world = hashlib.sha1(json.dumps([sc.world.name, rna_dump(sc.world), node_tree_dump(sc.world.node_tree)],
                                        default=str).encode()).hexdigest()
    render = hashlib.sha1(json.dumps([rna_dump(sc.render), rna_dump(sc.render.image_settings),
                                      rna_dump(getattr(sc, "eevee", None)), rna_dump(sc.view_settings),
                                      sc.display_settings.display_device, sc.frame_start, sc.frame_end],
                                     default=str).encode()).hexdigest()
    scene = {k: str(sc[k]) for k in sc.keys() if not k.startswith(("_", "HBC_S31_"))}
    dup = sorted(n for n in objs if re.search(r"\.\d{3}$", n))
    return {"objects": objs, "collections": colls, "texts": texts, "materials": mats, "world": world,
            "render": render, "scene": scene, "camera": sc.camera.name if sc.camera else None,
            "duplicate_names": dup, "seconds": round(time.time() - t0, 1),
            "counts": {"objects": len(objs), "meshes": len(cache), "materials": len(mats), "texts": len(texts),
                       "collections": len(colls)}}


def snapshot_digest(s):
    core = {k: v for k, v in s.items() if k != "seconds"}
    return hashlib.sha1(json.dumps(core, sort_keys=True, default=str).encode()).hexdigest()


def compare31(before, after, allowed_vis):
    bo, ao = before["objects"], after["objects"]
    out = OrderedDict()
    out["objects_checked"] = len(bo)
    out["objects_modified"] = sorted(k for k in bo if k in ao and bo[k] != ao[k])
    out["objects_missing"] = sorted(k for k in bo if k not in ao)
    out["objects_added_outside_stage3_1"] = sorted(k for k in ao if k not in bo)
    vis, colls = [], []
    for k, v in before["collections"].items():
        w = after["collections"].get(k)
        if w is None or w["core"] != v["core"]:
            colls.append(k)
        elif w["exclude"] != v["exclude"]:
            (vis if k in allowed_vis else colls).append(k)
    out["collections_checked"] = len(before["collections"])
    out["collections_changed"] = sorted(colls)
    out["visibility_changes_by_request"] = OrderedDict(
        (k, {"before_excluded": before["collections"][k]["exclude"], "after_excluded": after["collections"][k]["exclude"]})
        for k in sorted(vis))
    out["texts_checked"] = len(before["texts"])
    out["texts_changed"] = sorted(k for k in before["texts"] if before["texts"][k] != after["texts"].get(k))
    out["materials_checked"] = len(before["materials"])
    out["materials_changed"] = sorted(k for k in before["materials"]
                                      if before["materials"][k] != after["materials"].get(k))
    out["materials_added"] = sorted(k for k in after["materials"] if k not in before["materials"])
    out["world_changed"] = before["world"] != after["world"]
    out["render_settings_changed"] = before["render"] != after["render"]
    sb, sa = before["scene"], after["scene"]
    out["scene_props_changed"] = sorted(k for k in set(sb) | set(sa) if sb.get(k) != sa.get(k) and k != "HBC_Stage")
    out["scene_stage"] = {"before": sb.get("HBC_Stage"), "after": sa.get("HBC_Stage")}
    out["scene_camera"] = {"before": before["camera"], "after": after["camera"]}
    out["duplicate_names"] = after["duplicate_names"]
    out["intact"] = not (out["objects_modified"] or out["objects_missing"] or out["objects_added_outside_stage3_1"]
                         or colls or out["texts_changed"] or out["materials_changed"] or out["materials_added"]
                         or out["world_changed"] or out["render_settings_changed"] or out["scene_props_changed"]
                         or before["camera"] != after["camera"] or after["duplicate_names"])
    out["method"] = ("sha1 per object of mesh data (vertices 0.1 mm, topology, smoothing, material slots), own transform "
                     "(matrix_basis, parent inverse, constraints), "
                     "parent, modifiers (incl. the HBC_S3_BWO proposed-opening Booleans), custom properties, collections, "
                     "visibility and object data (cameras / lights); collections (content, children, flags); every text "
                     "block; every material (node tree); world; render settings; scene properties and camera")
    return out


# =============================================================================
# 4. VALIDATOR 3.1 (Stage 3 validator, H7 without tolerance, Stage 3.1 checks)
# =============================================================================
def make_validator31():
    class Validator31(S3.Validator):
        """Stage 3 rules H1-H9 unchanged; H7 applied with tolerance self.tol (0 in Stage 3.1) and the
        lane-specific points of the Stage 3.1 beam hangers; extra checks for the new hangers."""

        def __init__(self, g, obs, tol=H7_TOL):
            super().__init__(g, obs)
            self.tol = tol
            self.allp = {}
            self.n_spans = 0
            self.max_ratio = (0.0, None)

        def clashes(self):
            super().clashes()
            self.s31_checks()

        def s31_checks(self):
            """New hangers vs every element within 0.5 m that Stage 3 would not test against them: existing
            supports (Stage 3 skips support vs support) and the other pipes clamped by the same set (excluded
            from H3 as held runs). Hard clash -> H3 HARD; < 25 mm -> H3 SOFT (supports). The minimum
            clearance is recorded."""
            g = self.g
            keys = list(getattr(g, "s31_keys", []))
            st = {"hangers": len(keys), "neighbour_pairs_within_0_5m": 0, "bbox_overlaps_bvh_tested": 0,
                  "min_clear_to_supports_m": None, "min_clear_to_other_clamped_pipes_m": None}
            self.stats["s31_checks"] = st
            if not keys:
                return
            plans = getattr(g, "s31_plans", {})
            sups = [k for k in self.geo if g.by_key[k].cls == "Pipe Support"]
            gh = S3.GridHash(2.0)
            for i, k in enumerate(sups):
                gh.insert(i, self.geo[k][0])
            near = 0.5

            def grow(bb, d):
                return [bb[0] - d, bb[1] - d, bb[2] - d, bb[3] + d, bb[4] + d, bb[5] + d]

            def clearance(verts, bvh):
                best = near
                for v in verts:
                    h = bvh.find_nearest(Vector(v), near)
                    if h[0] is not None and h[3] < best:
                        best = h[3]
                return best
            m_sup, m_lane = near, near
            for k in keys:                              # new hanger vs every other support
                bb, bvh, ebb, ebvh, verts = self.geo[k]
                for i in sorted(gh.query(grow(bb, near))):
                    ko = sups[i]
                    if ko == k:
                        continue
                    obb, obvh, oebb, oebvh, ov = self.geo[ko]
                    if not S3.aabb_hit(grow(bb, near), obb):
                        continue
                    st["neighbour_pairs_within_0_5m"] += 1
                    cl = min(clearance(verts, obvh), clearance(ov, bvh))
                    m_sup = min(m_sup, cl)
                    typ = None
                    if S3.aabb_hit(bb, obb):
                        st["bbox_overlaps_bvh_tested"] += 1
                        if bvh.overlap(obvh):
                            typ = "HARD"
                    if typ is None and (ebvh.overlap(obvh) or oebvh.overlap(bvh) or cl < S3.CLEARANCE):
                        typ = "SOFT"
                    if typ:
                        self.add("H3", k, other=ko, other_kind="HYD", other_cat=g.by_key[ko].typ, clash=typ,
                                 measured=0.0 if typ == "HARD" else round(cl, 4), limit=S3.CLEARANCE, unit="m",
                                 point=S3.rnd([(bb[j] + bb[j + 3]) / 2 for j in range(3)]), bbox=S3.rnd(bb),
                                 other_bbox=S3.rnd(obb), detail="Stage 3.1 check: new hanger vs support")
            for k in keys:                              # clevis / rod of one pipe vs the other clamped pipes (hard)
                plan = plans[k]
                runs = {ln["run"] for ln in plan["lanes"]}
                for i, ln in enumerate(plan["lanes"]):
                    gi = S3.Geo(0.0, 0.004)
                    beam_hanger(gi, plan, only=i)
                    bbi, bvhi = S3.bbox_of(gi.v), BVHTree.FromPolygons(gi.v, gi.f)
                    for rk in sorted(runs - {ln["run"]}):
                        for ek in g.runs[rk]["keys"]:
                            ge = self.geo.get(ek)
                            if ge is None or not S3.aabb_hit(grow(bbi, near), ge[0]):
                                continue
                            st["neighbour_pairs_within_0_5m"] += 1
                            m_lane = min(m_lane, clearance(gi.v, ge[1]), clearance(ge[4], bvhi))
                            if S3.aabb_hit(bbi, ge[0]):
                                st["bbox_overlaps_bvh_tested"] += 1
                                if bvhi.overlap(ge[1]):
                                    self.add("H3", k, other=ek, other_kind="HYD", other_cat=g.by_key[ek].typ,
                                             clash="HARD", measured=0.0, limit=S3.CLEARANCE, unit="m",
                                             point=S3.rnd(ln["q"]), bbox=S3.rnd(bbi), other_bbox=S3.rnd(ge[0]),
                                             detail=f"Stage 3.1 check: clevis / rod of the {ln['sys']} pipe vs "
                                                    f"another clamped pipe")
            st["min_clear_to_supports_m"] = round(m_sup, 4) if m_sup < near else f">= {near}"
            st["min_clear_to_other_clamped_pipes_m"] = round(m_lane, 4) if m_lane < near else f">= {near}"

        def span_check(self, rk, pts, roof_main=False):
            """Copy of Stage 3 Validator.span_check with the tolerance as a parameter and the Stage 3.1
            lane points (each beam hanger supports exactly the pipes it clamps)."""
            g = self.g
            r = g.runs[rk]
            V, cum = r["V"], r["cum"]
            if roof_main:
                j = next(k for k in range(len(V) - 1) if abs(V[k + 1].z - V[k].z) > 1e-3)
                L_end = cum[j]
            else:
                L_end = r["L"]
            if pts is None:
                ss = list(r.get("sup_s", []))
            else:
                ss = [S3.poly_project(V, Vector(p), plan=False) for p in pts]
                ss = [s for s, p in zip(ss, pts) if (self.point_at(r, s) - Vector(p)).to_2d().length < 1.0
                      and abs(self.point_at(r, s).z - Vector(p).z) < 0.5]
            s31 = []
            for p in getattr(g, "s31_lane_pts", {}).get(rk, ()):
                s = S3.poly_project(V, Vector(p), plan=False)
                if (self.point_at(r, s) - Vector(p)).length < 0.005:
                    s31.append(s)
            ss += s31
            fixed = [0.0, L_end]
            for k in range(len(V) - 1):
                if abs(V[k + 1].z - V[k].z) > 1e-3 and cum[k] < L_end:
                    fixed += [cum[k], min(cum[k + 1], L_end)]
            allp = sorted(set([round(s, 4) for s in ss + fixed if s <= L_end + 1e-6]))
            self.allp[rk] = (allp, sorted(round(s, 4) for s in s31))
            for a, b in zip(allp, allp[1:]):
                mid = (a + b) / 2
                if self.is_vertical(r, mid):
                    continue
                k = sum(1 for t in r["tap_s"] if t < mid)
                dn = min(r["dns"][max(0, k - 1):k + 1] or r["dns"])
                lim = S3.support_spacing(dn)
                self.n_spans += 1
                if (b - a) / lim > self.max_ratio[0]:
                    self.max_ratio = ((b - a) / lim, rk, round(b - a, 3), lim)
                if b - a > lim + self.tol:
                    el = self.elem_at(r, mid)
                    p = self.point_at(r, mid)
                    self.add("H7", el, measured=round(b - a, 3), limit=lim, unit="m", point=S3.rnd(p), run=rk,
                             span=[round(a, 3), round(b, 3)], tolerance=self.tol)
            return 1

        def supports_only(self):
            """Rule H7 alone, with the Stage 3 'worst span per element' reduction."""
            self.findings = []
            self.supports()
            worst = {}
            for f in self.findings:
                if f["rule"] == "H7" and (f["element"] not in worst or f["measured"] > worst[f["element"]]["measured"]):
                    worst[f["element"]] = f
            self.findings = list(worst.values())
            return self.findings

    return Validator31


def h7_key(f):
    return (f["element"], f.get("run"), tuple(f.get("span") or ()), f["measured"], f["limit"])


# =============================================================================
# 5. BEAM HANGER GEOMETRY AND SEARCH
# =============================================================================
def beam_hanger(geo, plan, only=None):
    """Beam-mounted clevis hanger set: per clamped pipe a clevis band around the insulation, swivel
    nut, M10 rod, lock nut and a 60x60x6 fixing plate on the beam soffit (post-installed M10 anchor)."""
    ax = Vector(plan["beam_axis"]).normalized()
    ay = Vector((-ax.y, ax.x, 0.0))
    t = Vector(plan["t"])
    for i, ln in enumerate(plan["lanes"]):
        if only is not None and i != only:
            continue
        q = Vector(ln["q"])
        br = ln["r"] + 0.004
        geo.cyl(q - t * BAND_HALF, q + t * BAND_HALF, br, seg=12, mat=1)                    # clevis band
        zb = q.z + br
        top = ln["soffit"] - geo.cut                                                        # fixing plane
        geo.cyl(Vector((q.x, q.y, zb - 0.002)), Vector((q.x, q.y, zb + 0.020)), NUT_R, seg=6, mat=1)   # swivel nut
        geo.cyl(Vector((q.x, q.y, zb)), Vector((q.x, q.y, top - PLATE_T)), ROD_R, seg=6, mat=1)       # M10 rod
        geo.cyl(Vector((q.x, q.y, top - PLATE_T - NUT_H)), Vector((q.x, q.y, top - PLATE_T)), NUT_R, seg=6, mat=1)
        geo.obox(Vector((q.x, q.y, top - PLATE_T / 2)), ax, ay, PLATE_HALF, PLATE_HALF, PLATE_T / 2, mat=0)  # plate


def rod_length(ln):
    return (ln["soffit"] - PLATE_T) - (ln["q"][2] + ln["r"] + 0.004)


class HangerPlanner:
    """Finds a beam-mounted hanger position for a strict H7 finding (never relaxes the criterion)."""

    def __init__(self, g, vgeo, obs):
        self.g, self.vgeo, self.obs = g, vgeo, obs
        self.keys = list(vgeo)
        self.gh = S3.GridHash(2.0)
        for i, k in enumerate(self.keys):
            self.gh.insert(i, vgeo[k][2])
        self.zones = []
        for zk in getattr(g, "reserve", []):
            bb = g.by_key[zk].extra["box"]
            vs = [(bb[0], bb[1], bb[2]), (bb[3], bb[1], bb[2]), (bb[3], bb[4], bb[2]), (bb[0], bb[4], bb[2]),
                  (bb[0], bb[1], bb[5]), (bb[3], bb[1], bb[5]), (bb[3], bb[4], bb[5]), (bb[0], bb[4], bb[5])]
            self.zones.append((zk, bb, BVHTree.FromPolygons(vs, S3.BOX_FACES)))
        self.cols = [(it[0], it[2]) for it in obs.items if it[1] == "S1" and "_COL" in it[0].upper()]

    # ------------------------------------------------------------------ run geometry
    @staticmethod
    def seg_at(r, s):
        V, cum = r["V"], r["cum"]
        for k in range(len(V) - 1):
            if cum[k] - 1e-9 <= s <= cum[k + 1] + 1e-9 and cum[k + 1] - cum[k] > 1e-9:
                return k
        return None

    def straight(self, r, s):
        """Clevis band on straight horizontal pipe, clear of every fitting / valve / elbow."""
        k = self.seg_at(r, s)
        if k is None or abs(r["V"][k + 1].z - r["V"][k].z) > 1e-3:
            return False, "not on a horizontal straight"
        if s < 0.10 or s > r["L"] - 0.10:
            return False, "at a run end"
        m = NODE_MARGIN + BAND_HALF
        for n0, n1, kind, name, data in r["nodes"]:
            if n0 - m < s < n1 + m:
                return False, f"clevis on / within {NODE_MARGIN * 1000:.0f} mm of {'an' if kind[0] in 'aeiou' else 'a'} {kind}"
        return True, None

    def cross_lanes(self, bi, rk, s):
        g = self.g
        r = g.runs[rk]
        k = self.seg_at(r, s)
        p = S3.Validator.point_at(r, s)
        t = (r["V"][k + 1] - r["V"][k]).normalized()
        t = Vector((t.x, t.y, 0.0)).normalized()
        n = Vector((-t.y, t.x, 0.0))
        out = OrderedDict()
        for rk2 in bi["runs"]:
            r2 = g.runs[rk2]
            V2, cum2 = r2["V"], r2["cum"]
            best = None
            for k2 in range(len(V2) - 1):
                A, B = V2[k2], V2[k2 + 1]
                d = B - A
                L = d.length
                if L < 1e-6 or abs(d.z) > 1e-3:
                    continue
                t2 = d / L
                if abs(t2.dot(t)) < 0.999 or abs(A.z - p.z) > 0.30:
                    continue
                u = (A - p).dot(n)
                if abs(u) > 0.8:
                    continue
                w = (p + n * u - A).dot(t2)
                if w < -1e-6 or w > L + 1e-6:
                    continue
                if best is None or abs(u) < abs(best[0]):
                    best = (u, cum2[k2] + max(0.0, min(L, w)))
            if best:
                out[rk2] = best
        return p, t, n, out

    # ------------------------------------------------------------------ structure above
    def ray_up(self, x, y, z0, reach=2.0):
        hits = []
        for name, kind, bb, bvh, cat in self.obs.query([x, y, z0, x, y, z0 + reach], 0.01):
            h = bvh.ray_cast(Vector((x, y, z0)), Vector((0, 0, 1)), reach)
            if h[0] is not None:
                hits.append((h[0].z, name, kind, h[1], bb))
        hits.sort(key=lambda x: (x[0], x[1]))
        return hits

    def anchor(self, x, y, z_top):
        """Fixing point on a beam soffit above (x, y): (info, None) or (None, reason)."""
        hits = self.ray_up(x, y, z_top)
        if not hits:
            return None, "no structure above"
        z, name, kind, nrm, bb = hits[0]
        if kind != "S1":
            return None, "ductwork between pipe and structure"
        if "_BEAM" not in name.upper():
            return None, "no beam above (slab or other element)"
        if nrm.z > -0.99:
            return None, "beam surface above not horizontal"
        axis = "x" if (bb[3] - bb[0]) >= (bb[4] - bb[1]) else "y"
        if axis == "x":
            c_p, lo_p, hi_p, c_a, lo_a, hi_a = y, bb[1], bb[4], x, bb[0], bb[3]
            ax = (1.0, 0.0, 0.0)
        else:
            c_p, lo_p, hi_p, c_a, lo_a, hi_a = x, bb[0], bb[3], y, bb[1], bb[4]
            ax = (0.0, 1.0, 0.0)
        edge = min(c_p - lo_p, hi_p - c_p)
        if edge < ANCHOR_EDGE_MIN - 1e-9:
            return None, f"anchor closer than {ANCHOR_EDGE_MIN * 1000:.0f} mm to a beam side"
        d_lo, d_hi = c_a - lo_a, hi_a - c_a
        end, end_at = (d_lo, lo_a) if d_lo <= d_hi else (d_hi, hi_a)
        col = None
        for cn, cb in self.cols:
            ca = (cb[0], cb[3]) if axis == "x" else (cb[1], cb[4])
            cp = (cb[1], cb[4]) if axis == "x" else (cb[0], cb[3])
            if ca[0] - 0.03 <= end_at <= ca[1] + 0.03 and cp[0] - 1e-3 <= c_p <= cp[1] + 1e-3 and \
                    cb[2] <= z + 0.01 and cb[5] >= z - 0.02:
                col = cn
                break
        need = ANCHOR_END_MIN if col else ANCHOR_EDGE_MIN
        if end < need - 1e-9:
            return None, f"anchor closer than {need * 1000:.0f} mm to the beam end"
        axv = Vector(ax)
        ayv = Vector((-axv.y, axv.x, 0.0))
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):            # fixing plate bears on a flat soffit
            pc = Vector((x, y, 0)) + axv * (sx * PLATE_HALF) + ayv * (sy * PLATE_HALF)
            hh = self.ray_up(pc.x, pc.y, z_top)
            if not hh or hh[0][1] != name or abs(hh[0][0] - z) > 1e-3:
                return None, "fixing plate not fully on the beam soffit"
        return {"beam": name, "soffit": z, "edge": edge, "end": end, "end_column": col, "axis": ax}, None

    # ------------------------------------------------------------------ clash pre-check (stricter than H3)
    def precheck(self, plan):
        held = {ln["run"] for ln in plan["lanes"]}
        hard, env = S3.Geo(0.0, 0.004), S3.Geo(S3.CLEARANCE, 0.03)
        beam_hanger(hard, plan)
        beam_hanger(env, plan)
        bb, bvh = S3.bbox_of(hard.v), BVHTree.FromPolygons(hard.v, hard.f)
        ebb, ebvh = S3.bbox_of(env.v), BVHTree.FromPolygons(env.v, env.f)
        verts = hard.v
        for name, kind, obb, obvh, cat in self.obs.query(ebb):
            if S3.aabb_hit(bb, obb) and bvh.overlap(obvh):
                return f"hard clash with {kind} {name}"
            if S3.aabb_hit(bb, obb) and S3.Validator.inside(obvh, Vector(verts[0])) and \
                    S3.Validator.inside(obvh, Vector(verts[len(verts) // 2])):
                return f"inside {kind} {name}"
            if ebvh.overlap(obvh):
                return f"clearance < 25 mm to {kind} {name}"
        for i in sorted(self.gh.query(ebb)):
            key = self.keys[i]
            sp = self.g.by_key[key]
            b2, bvh2, eb2, ebvh2, v2 = self.vgeo[key]
            if not S3.aabb_hit(ebb, b2) or sp.group in held:
                continue
            if S3.aabb_hit(bb, b2) and bvh.overlap(bvh2):
                return f"hard clash with {sp.typ} {key}"
            if ebvh.overlap(bvh2) or ebvh2.overlap(bvh):
                return f"clearance < 25 mm to {sp.typ} {key}"
        for i, ln in enumerate(plan["lanes"]):
            gi = S3.Geo(0.0, 0.004)
            beam_hanger(gi, plan, only=i)
            bbi, bvhi = S3.bbox_of(gi.v), BVHTree.FromPolygons(gi.v, gi.f)
            for j in sorted(self.gh.query(bbi)):
                key = self.keys[j]
                sp = self.g.by_key[key]
                if sp.group in held and sp.group != ln["run"]:
                    b2, bvh2 = self.vgeo[key][0], self.vgeo[key][1]
                    if S3.aabb_hit(bbi, b2) and bvhi.overlap(bvh2):
                        return f"{ln['sys']} clevis / rod clashes with the held {sp.sys} lane"
        for zk, zb, zbvh in self.zones:
            if S3.aabb_hit(bb, zb) and (bvh.overlap(zbvh) or all(zb[k] <= verts[0][k] <= zb[k + 3] for k in range(3))):
                return f"inside reserved zone {zk}"
        return None

    # ------------------------------------------------------------------ candidates
    def lane_entry(self, rk2, s2, anc, q):
        r2 = self.g.runs[rk2]
        sec = sum(1 for t in r2["tap_s"] if t < s2 - 1e-6)
        dn = r2["dns"][min(sec, len(r2["dns"]) - 1)]
        return OrderedDict(run=rk2, sys=r2["sys"], s=round(s2, 4), q=tuple(round(c, 5) for c in q), dn=dn,
                           r=S3.r_out(r2["fam"], dn, False), soffit=anc["soffit"], beam=anc["beam"],
                           edge=round(anc["edge"], 4), end=round(anc["end"], 4), end_column=anc["end_column"],
                           axis=anc["axis"])

    def candidate(self, bi, rk, s):
        """Geometric feasibility of a hanger at s on the failing lane rk."""
        r = self.g.runs[rk]
        ok, why = self.straight(r, s)
        if not ok:
            return None, why
        p, t, n, cross = self.cross_lanes(bi, rk, s)
        lanes, reasons = [], {}
        for rk2, (u, s2) in cross.items():
            r2 = self.g.runs[rk2]
            ok2, why2 = self.straight(r2, s2)
            if not ok2:
                reasons[rk2] = why2
                continue
            q = S3.Validator.point_at(r2, s2)
            sec = sum(1 for tt in r2["tap_s"] if tt < s2 - 1e-6)
            ro = S3.r_out(r2["fam"], r2["dns"][min(sec, len(r2["dns"]) - 1)], False)
            anc, why3 = self.anchor(q.x, q.y, q.z + ro + 0.004)
            if anc is None:
                reasons[rk2] = why3
                continue
            ln = self.lane_entry(rk2, s2, anc, q)
            L = rod_length(ln)
            if not (ROD_MIN <= L <= ROD_MAX):
                reasons[rk2] = f"rod length outside {ROD_MIN:.2f}-{ROD_MAX:.2f} m"
                continue
            ln["u"] = round(u, 4)
            lanes.append(ln)
        if rk not in {ln["run"] for ln in lanes}:
            return None, reasons.get(rk, "failing lane not reachable")
        axes = {tuple(ln["axis"]) for ln in lanes}
        if len(axes) > 1:                               # one plate orientation per set: keep the failing lane's beam
            ax0 = next(tuple(ln["axis"]) for ln in lanes if ln["run"] == rk)
            lanes = [ln for ln in lanes if tuple(ln["axis"]) == ax0]
        lanes.sort(key=lambda x: x["u"])
        return OrderedDict(t=tuple(round(c, 6) for c in t), beam_axis=lanes[0]["axis"], lanes=lanes,
                           all_lanes=len(lanes) == len(bi["runs"]), skipped=reasons), None

    def plan(self, f, rejected):
        g = self.g
        rk = f["run"]
        bkey = S3.bundle_of(rk)
        q, code, b = bkey.split("|")
        bi = g.bundle_info[(q, code, b)]
        a, bb_ = f["span"]
        lim = f["limit"]
        stats = defaultdict(int)
        cands = []
        n_steps = int(math.floor((bb_ - a - 2 * CAND_END_MARGIN) / CAND_STEP + 1e-9))
        for j in range(n_steps + 1):
            s = round(a + CAND_END_MARGIN + j * CAND_STEP, 4)
            if s - a > lim + 1e-9 or bb_ - s > lim + 1e-9:
                stats["sub-span over the limit"] += 1
                continue
            if (rk, s) in rejected:
                stats["rejected in an earlier REV6 attempt"] += 1
                continue
            c, why = self.candidate(bi, rk, s)
            if c is None:
                stats[why] += 1
                continue
            c["s"] = s
            c["sub_spans"] = [round(s - a, 3), round(bb_ - s, 3)]
            c["edge_min"] = round(min(ln["edge"] for ln in c["lanes"]), 4)
            cands.append(c)
        cands.sort(key=lambda c: (not c["all_lanes"], -c["edge_min"], max(c["sub_spans"]), c["s"]))
        n_geo = len(cands)
        for c in cands:
            why = self.precheck(c)
            if why:
                stats["clash pre-check: " + re.sub(r" \S+\|\S+$| \S*_\S+$", "", why)] += 1
                continue
            c.update(run=rk, bkey=bkey, quad=q, level=code, bundle=b, wing=bi["wing"], span_before=[a, bb_],
                     measured_before=f["measured"], limit=lim)
            return c, {"candidates": n_steps + 1, "geometric_ok": n_geo, "rejections": dict(sorted(stats.items()))}
        return None, {"candidates": n_steps + 1, "geometric_ok": n_geo, "rejections": dict(sorted(stats.items()))}


def covers(plan, f):
    """An existing plan already supports the run of finding f inside its span (both sub-spans OK)."""
    a, b = f["span"]
    for ln in plan["lanes"]:
        if ln["run"] == f["run"] and a + 1e-6 < ln["s"] < b - 1e-6 and ln["s"] - a <= f["limit"] + 1e-9 \
                and b - ln["s"] <= f["limit"] + 1e-9:
            return True
    return False


def add_hangers(g, plans):
    """Register the hanger sets as Stage 3 support specs (Pipe Support, sys HSUP)."""
    g.s31_lane_pts = defaultdict(list)
    g.s31_keys, g.s31_plans = [], {}
    per_bundle = defaultdict(int)
    for plan in plans:
        j = per_bundle[plan["bkey"]]
        per_bundle[plan["bkey"]] += 1
        key = f"{plan['bkey']}|SUP|BM|{j}"
        plan["key"] = key
        qs = [Vector(ln["q"]) for ln in plan["lanes"]]
        extra = OrderedDict(
            bundle=plan["bkey"], role="beam-mounted intermediate hanger - Stage 3.1 correction of a strict H7 span",
            size="M10 rod + clevis per pipe, 60x60x6 plate, M10 anchor", stage=3.1,
            beam=sorted({ln["beam"] for ln in plan["lanes"]}),
            beam_soffit_z=round(min(ln["soffit"] for ln in plan["lanes"]), 4),
            held_lanes=[ln["sys"] for ln in plan["lanes"]],
            clevis_dn=[ln["dn"] for ln in plan["lanes"]],
            rod_lengths_m=[round(rod_length(ln), 3) for ln in plan["lanes"]],
            anchor_edge_distance_m=round(min(ln["edge"] for ln in plan["lanes"]), 3),
            anchor_end_distance_m=round(min(ln["end"] for ln in plan["lanes"]), 3),
            end_column=sorted({ln["end_column"] for ln in plan["lanes"] if ln["end_column"]}),
            failing_lane=plan["run"], span_before_m=plan["measured_before"], sub_spans_m=plan["sub_spans"],
            limit_m=plan["limit"], resolves=list(plan.get("resolves_keys", [])))
        build = (lambda geo, plan=plan: beam_hanger(geo, plan))
        S3.add_support(g, key, HANGER_TYPE, plan["level"], plan["wing"], ("S31", plan["level"]), build,
                       [ln["run"] for ln in plan["lanes"]], [tuple(qs[0]), tuple(qs[-1])], extra, "FLOOR")
        g.s31_keys.append(key)
        g.s31_plans[key] = plan
        for ln in plan["lanes"]:
            g.s31_lane_pts[ln["run"]].append(tuple(ln["q"]))
    return g.s31_keys


# =============================================================================
# 6. REPRODUCTION OF STAGE 3 (REV0 -> REV5)
# =============================================================================
def stage3_ids(hist):
    g0, gf = hist[0]["g"], hist[-1]["g"]
    order0, orderf = S3.ordered(g0), S3.ordered(gf)
    ids = {}
    for n, sp in enumerate(order0, 1):
        ids[sp.key] = S3.make_id(sp, n)
    nxt = len(order0)
    for sp in orderf:
        if sp.key not in ids:
            nxt += 1
            ids[sp.key] = S3.make_id(sp, nxt)
    for h in hist[1:-1]:
        for sp in S3.ordered(h["g"]):
            if sp.key not in ids:
                nxt += 1
                ids[sp.key] = S3.make_id(sp, nxt)
    return ids, nxt, orderf


def bwo_state():
    out = {}
    for ob in bpy.data.objects:
        mds = [(m.name, m.object.name if m.object else None, m.operation, m.solver, m.use_self)
               for m in ob.modifiers if m.name.startswith(S3.BWO_PREFIX)]
        if mds:
            out[ob.name] = mds
    c = bpy.data.collections.get(S3.COLL["BWO"])
    for ob in (c.objects if c else []):
        out["CUT:" + ob.name] = (S3.signature(ob), ob.get("HYD_host"), ob.get("HYD_openings"), ob.display_type,
                                 ob.hide_render)
    return out


def reproduce(hist, ids, orderf, meta3, J3, Q3_text, Q5, bwo0, bwo1):
    out = OrderedDict()
    E = meta3["elements"]
    byk = {e["key"]: e for e in E}
    mism = []
    for n, sp in enumerate(orderf, 1):
        e = byk.get(sp.key)
        if e is None or e["id"] != ids[sp.key] or e["path"] != [S3.rnd(p) for p in sp.path] or e["draw_order"] != n:
            mism.append(sp.key)
    out["elements_regenerated"] = len(orderf)
    out["elements_in_stage3_text"] = len(E)
    out["element_mismatches"] = len(mism) + abs(len(E) - len(orderf))
    out["element_mismatch_examples"] = mism[:10]
    missing_obj = [e["object"] for e in E if e.get("object") and e["object"] not in bpy.data.objects]
    out["stage3_objects_present"] = len(E) - len(missing_obj)
    out["stage3_objects_missing"] = missing_obj[:10]
    rd = []
    for h, r in zip(hist, J3["validation_rounds"]):
        rd.append(len(h["g"].specs) == r["elements"] and h["v"].stats["by_rule"] == r["findings_by_rule"]
                  and h["revision"] == r["revision"])
    out["validation_rounds_match"] = len(hist) == len(J3["validation_rounds"]) and all(rd)
    out["validation_rounds"] = [{"revision": h["revision"], "elements": len(h["g"].specs),
                                 "findings": h["v"].stats["by_rule"]} for h in hist]
    out["quantities_match"] = (json.dumps(Q5, indent=1) + "\n") == Q3_text
    out["proposed_openings_state_identical"] = bwo0 == bwo1
    out["proposed_openings"] = sum(len(v) for v in hist[-1]["design"].bwo.values())
    out["ok"] = (out["element_mismatches"] == 0 and not missing_obj and out["validation_rounds_match"]
                 and out["quantities_match"] and out["proposed_openings_state_identical"])
    return out


# =============================================================================
# 7. FINDINGS, MARKERS, RECORDS
# =============================================================================
QUAD_NAMES = {"SW": "south-west", "NW": "north-west", "SE": "south-east", "NE": "north-east"}


def marker31(name, boxes, mat, coll, props):
    geo = S3.Geo()
    for bb in boxes:
        pad = 0.10
        b = [bb[0] - pad, bb[1] - pad, bb[2] - pad, bb[3] + pad, bb[4] + pad, bb[5] + pad]
        S3.outline(geo, b, 0.05 if max(b[3] - b[0], b[4] - b[1]) > 3.0 else 0.03)
    ob = make_object31(name, geo, [mat], coll, props)
    ob.hide_render = False
    return ob.name


def pipe_kg_m(fam, dn):
    od, wall = S3.PIPE[dn]
    di = od - 2 * wall
    ti = S3.insul_mm(fam, dn, False)
    steel = math.pi / 4 * (od ** 2 - di ** 2) * 1e-6 * STEEL_RHO
    water = math.pi / 4 * di ** 2 * 1e-6 * 1000.0
    ins = math.pi / 4 * ((od + 2 * ti) ** 2 - od ** 2) * 1e-6 * INSUL_RHO
    return steel + water + ins


def rod_loads(plan, v6):
    """Unfactored load per rod: pipe + water + insulation over the tributary length (half of each
    adjacent span along the clamped pipe in REV6)."""
    out = []
    for ln in plan["lanes"]:
        allp = v6.allp.get(ln["run"], ([], []))[0]
        s = round(ln["s"], 4)
        lo = max([x for x in allp if x < s - 1e-6], default=s)
        hi = min([x for x in allp if x > s + 1e-6], default=s)
        trib = (hi - lo) / 2
        kgm = pipe_kg_m(S3.fam_of(ln["sys"]), ln["dn"])
        out.append(OrderedDict(lane=ln["sys"], dn=ln["dn"], spans_m=[round(s - lo, 3), round(hi - s, 3)],
                               tributary_m=round(trib, 3), kg_per_m=round(kgm, 2),
                               load_kN=round(kgm * 9.81 * trib / 1000.0, 4)))
    return out


# =============================================================================
# 8. VIEWS (detail camera, never rendered here) AND LOCAL RENDERS
# =============================================================================
def add_camera31(C, name, loc, target, lens):
    cam = bpy.data.cameras.new(name)
    cam.lens, cam.sensor_width, cam.clip_start, cam.clip_end = lens, 36.0, 0.05, 900.0
    ob = bpy.data.objects.new(name, cam)
    ob.location = Vector(loc)
    ob.rotation_euler = (Vector(target) - ob.location).to_track_quat("-Z", "Y").to_euler()
    ob["HBC_Stage"] = STAGE
    C["VIEW"].objects.link(ob)
    return ob


def detail_camera(site, C, obs, hanger_objs, plans):
    """Interior camera on the L03 south-west hanger set: position chosen from candidates so that every
    rod, clevis and plate is inside the frame and not hidden by structure or ductwork (ray casts)."""
    pl = next((p for p in plans if p["level"] == "L03" and p["quad"] == "SW"), None) or \
        next((p for p in plans if p["level"] == "L03"), None) or (plans[0] if plans else None)
    if pl is None:
        return None, {"note": "no hanger"}
    lvi = next(i for i in site.occ if site.code(i) == pl["level"])
    L = site.lv(lvi)
    pts = []
    for ln in pl["lanes"]:
        q = Vector(ln["q"])
        pts += [q, Vector((q.x, q.y, (q.z + ln["soffit"]) / 2)), Vector((q.x, q.y, ln["soffit"] - 0.01))]
    c = sum(pts, Vector()) / len(pts)
    scene = bpy.context.scene
    tried = []
    for dx, dy, dz, lens in ((-2.6, -2.4, 1.65, 24.0), (-2.6, 2.4, 1.65, 24.0), (2.0, -2.6, 1.65, 24.0),
                             (-1.8, -1.6, 1.80, 20.0), (-3.4, -0.6, 1.70, 24.0), (-0.6, -3.4, 1.70, 24.0)):
        loc = Vector((c.x + dx, c.y + dy, L["z"] + dz))
        ok_los, ok_frame = 0, 0
        cam = add_camera31(C, "CAM_HYD_S31_tmp", loc, c, lens)
        bpy.context.view_layer.update()
        for p in pts:
            v = world_to_camera_view(scene, cam, p)
            if 0.04 <= v.x <= 0.96 and 0.04 <= v.y <= 0.96 and v.z > 0:
                ok_frame += 1
            d = p - loc
            dist = d.length
            blocked = False
            for name, kind, bb, bvh, cat in obs.query([min(loc.x, p.x), min(loc.y, p.y), min(loc.z, p.z),
                                                       max(loc.x, p.x), max(loc.y, p.y), max(loc.z, p.z)]):
                if kind == "S1" and (bb[2] > L["zn"] + 0.05 or bb[5] < L["z"] - 0.05):
                    continue                            # hidden in the interior view mode
                h = bvh.ray_cast(loc, d.normalized(), dist - 0.03)
                if h[0] is not None:
                    blocked = True
                    break
            ok_los += 0 if blocked else 1
        cam_data = cam.data
        bpy.data.objects.remove(cam)
        bpy.data.cameras.remove(cam_data)
        tried.append({"location": S3.rnd(loc), "lens": lens, "in_frame": ok_frame, "line_of_sight": ok_los,
                      "points": len(pts)})
        if ok_frame == len(pts) and ok_los == len(pts):
            ob = add_camera31(C, f"CAM_HYD_S31_{pl['level']}_BeamHanger_{pl['quad']}", loc, c, lens)
            ob["HYD_view"] = f"s31_hanger_{pl['level']}"
            ob["HYD_view_mode"] = "interior"
            ob["HYD_render_file"] = f"HBC_S31_08_{pl['level']}_BeamHanger_Detail.png"
            ob["HYD_target"] = json.dumps(S3.rnd(c))
            return ob, {"camera": ob.name, "hanger": pl["key"], "target": S3.rnd(c), "tried": tried}
    return None, {"note": "no unobstructed camera position found", "tried": tried}


RENDER_JOBS31 = [("08_L03_BeamHanger_Detail", "s31_hanger_L03", "interior")]


def render_views31(site, cams, out_dir, samples=None, res=None, only=None, dry=False):
    """Local preview renders: the Stage 3 views plus the Stage 3.1 detail view, every issue marker hidden
    (clean renders). Visibility changes are temporary (Stage 3 ViewState) and restored."""
    sc = bpy.context.scene
    rs = sc.render
    saved = (sc.camera, rs.resolution_x, rs.resolution_y, rs.resolution_percentage, rs.filepath,
             rs.image_settings.file_format, sc.eevee.taa_render_samples)
    if res:
        rs.resolution_x, rs.resolution_y, rs.resolution_percentage = res[0], res[1], 100
    if samples:
        sc.eevee.taa_render_samples = samples
    rs.image_settings.file_format = "PNG"
    os.makedirs(out_dir, exist_ok=True)
    s1 = [ob for ob in bpy.data.collections[S3.STAGE1_ROOT].all_objects if ob.type == "MESH"]
    keep_iso = {ob.name for ob in bpy.data.collections["00_SITE_GRIDS_LEVELS"].all_objects} \
        if bpy.data.collections.get("00_SITE_GRIDS_LEVELS") else set()
    hv = bpy.data.collections.get(S3.HVAC_ROOT)
    hvac_colls = [c.name for c in hv.children] if hv else []
    markers = marker_collections() + [COLL31[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED")]
    hang = {code: HANGER_COLL.format(code=code) for code in (site.code(i) for i in site.occ)}
    L3 = site.lv(2)
    files, report = [], []
    vs = S3.ViewState()
    for fname, ck, mode in list(S3.RENDER_JOBS) + RENDER_JOBS31:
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
            for i in site.occ:
                code = site.code(i)
                vs.exclude(f"HYD_{code}", code != L3["code"])
                vs.exclude(f"HVAC_{code}", code != L3["code"])
                vs.exclude(hang[code], code != L3["code"])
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
        n_mk = sum(1 for ob in vis if "HYD_marker" in ob.keys() or ob.name.startswith(("HYD_ISSUE_", "HYD_S31_ISSUE_")))
        n_h = sum(1 for ob in vis if ob.name.startswith("HYD_S31_BeamHanger_"))
        report.append({"view": ck, "file": f"HBC_S31_{fname}.png", "mode": mode, "visible_mesh_objects": len(vis),
                       "visible_markers": n_mk, "visible_s31_hangers": n_h})
        if not dry:
            sc.camera = cams[ck]
            path = os.path.join(out_dir, f"HBC_S31_{fname}.png")
            rs.filepath = path
            t0 = time.time()
            bpy.ops.render.render(write_still=True)
            files.append(path)
            log(f"render {fname} ({time.time() - t0:.1f} s)")
        else:
            log(f"dry run {ck}: {len(vis)} visible meshes, {n_mk} markers, {n_h} Stage 3.1 hangers")
        vs.restore()
    (sc.camera, rs.resolution_x, rs.resolution_y, rs.resolution_percentage, rs.filepath,
     rs.image_settings.file_format, sc.eevee.taa_render_samples) = saved
    return files, report


def collect_cams():
    cams = {}
    for cn in (S3.COLL["VIEW"], COLL31["VIEW"]):
        c = bpy.data.collections.get(cn)
        for ob in (c.objects if c else []):
            if ob.type == "CAMERA" and "HYD_view" in ob:
                cams[ob["HYD_view"]] = ob
    return cams


def render_only31(a):
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    global S3
    S3, _, _ = load_stage3(a["s3"])
    if bpy.data.collections.get(COLL31["ROOT"]) is None:
        raise RuntimeError("no Stage 3.1 model found - open HORIZON_BC_STAGE_03_1.blend or pass --in")
    site = S3.Site()
    base = os.path.dirname(bpy.data.filepath) or os.getcwd()
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base, REPORT_DIR)
    files, rep = render_views31(site, collect_cams(), os.path.join(rep_dir, "renders"), a["samples"], a["res"],
                                a["views"], dry=a["dry_run"])
    log(f"{len(files)} renders written to {os.path.join(rep_dir, 'renders')}" if not a["dry_run"]
        else f"dry run: {len(rep)} views checked, nothing rendered")
    return rep


# =============================================================================
# 9. REPORT TEXT
# =============================================================================
def fmt_xyz(p):
    return "(" + ", ".join(f"{c:.3f}" for c in p) + ")"


def report31(R, s3_report):
    L = []
    w = L.append
    bar = "=" * 100
    sub = "-" * 100
    w(bar)
    w(" HORIZON BUSINESS CENTER - STAGE 3.1 - HEATING & COOLING FINAL CORRECTIONS - VALIDATION REPORT")
    w(bar)
    w(" " + S3.DISCLAIMER)
    run = R["run"]
    w(f" Script {run['script']} (uses {S3_SCRIPT}, sha1 {run['stage3_script_sha1'][:12]}) | Blender {run['blender']}")
    w(f" Input {os.path.basename(run['input'])} | run {run['seconds']} s | {run['date']} | final revision REV6")
    w(f" Previous Stage 3.1 run rolled back: {run['rolled_back_previous_stage3_1']} | baseline digest "
      f"{R['integrity']['baseline_digest'][:16]}")
    w("")
    C = R["counters"]
    w("1. SUMMARY")
    w(f"   Stage 3 (REV5) left 16 support-spacing findings unresolved (CHW return, 1.861-1.870 m, criterion 1.80 m).")
    w(f"   Stage 3.1 re-checked rule H7 strictly and found {R['n_strict']} spans over the criterion at REV5: the 16 "
      f"known ones plus {R['n_strict'] - R['n_s3_unresolved']} spans of 1.821-1.830 m that Stage 3 had accepted with an "
      f"undocumented +0.05 m tolerance.")
    w(f"   Corrections: {R['n_hangers']} beam-mounted clevis hanger sets ({R['n_rods']} M10 rods / anchors) - no change "
      f"to the building structure, no change to any existing element.")
    w(f"   REV6 validation (all rules H1-H9, H7 strict): {R['rev6_total']} findings "
      f"{json.dumps(R['rev6_by_rule'])}.")
    w(f"   Strict H7 findings: resolved {R['n_resolved31']}, unresolved {R['n_unresolved31']}.")
    w(f"   Findings register REV0-REV6: {C['findings_total']} findings -> resolved {C['resolved']} (of which "
      f"{C['resolved_pending_approval']} pending structural approval of proposed openings), unresolved {C['unresolved']}.")
    w(f"   Proposed openings: {C['proposed_openings']} - {STATUS_OPENINGS} ({STATUS_OPENINGS_UK}); approved: "
      f"{C['proposed_openings_approved']}.")
    lp = R["load_path"]
    w(f"   Open observation {lp['id']} (independent geometric check, not a Stage 3 rule): support load path - "
      f"{lp['pairs_gap_gt_1mm']} of {lp['pairs']} support-pipe contacts")
    w(f"      have an air gap of up to {lp['max_gap_mm']} mm between insulation and support steel (packers / shoes not "
      f"modelled in Stage 3); correction proposed, awaiting decision (section 7).")
    w(f"   Earlier stages intact: {R['integrity']['intact']} ({R['integrity']['objects_checked']} objects, "
      f"{R['integrity']['texts_checked']} text blocks, {R['integrity']['materials_checked']} materials checked).")
    w("")
    rp = R["reproduction"]
    w("2. REPRODUCTION OF STAGE 3 (precondition - nothing is changed without it)")
    w(f"   The unmodified Stage 3 script was run as a module on the Stage 3 model: REV0 -> REV5 in "
      f"{len(rp['validation_rounds'])} rounds.")
    w(f"   elements regenerated {rp['elements_regenerated']} / Stage 3 elements text {rp['elements_in_stage3_text']}; "
      f"mismatches (ID, path, draw order) {rp['element_mismatches']}; Stage 3 objects present "
      f"{rp['stage3_objects_present']}")
    w(f"   validation rounds identical (elements, findings by rule): {rp['validation_rounds_match']}; REV5 quantities "
      f"byte-identical: {rp['quantities_match']}; proposed openings (modifiers, cutters) identical after the "
      f"re-run: {rp['proposed_openings_state_identical']}")
    w(f"   Stage 3 H7 check with the Stage 3 tolerance (+{S3_H7_TOL} m) reproduces the 16 Stage 3 findings: "
      f"{R['tol_reproduced']}")
    w("")
    w("3. CRITERIA (never relaxed)")
    w("   H1-H6, H8, H9: unchanged (see Stage 3 report, appendix A, section 5).")
    w("   H7 support spacing: max unsupported horizontal span <= 1.8 (<=DN20), 2.4 (<=DN32), 2.7 (<=DN50), 3.0 "
      "(<=DN80), 3.6 (DN100), 4.2 (<=DN150), 4.8 m (DN200).")
    w(f"      Stage 3 code accepted spans up to criterion + {S3_H7_TOL} m (Validator.span_check: 'b - a > lim + 0.05'); "
      "this tolerance was not documented in the Stage 3 report.")
    w("      Stage 3.1 applies the criterion exactly as written (tolerance 0). This is stricter, never weaker.")
    w("   Stage 3.1 hanger acceptance (all must hold, otherwise the finding stays UNRESOLVED):")
    w(f"      - both new sub-spans <= criterion; clevis on straight pipe >= {NODE_MARGIN * 1000:.0f} mm clear of "
      "elbows, tees, valves, reducers and caps")
    w("      - first surface above every rod = horizontal soffit of a beam (no slab, no duct in between); fixing plate "
      "60x60 mm fully on the soffit")
    w(f"      - anchor axis >= {ANCHOR_EDGE_MIN * 1000:.0f} mm from a free beam edge, >= {ANCHOR_END_MIN * 1000:.0f} mm "
      "from a beam end that frames into a column; rod length "
      f"{ROD_MIN:.2f}-{ROD_MAX:.2f} m")
    w("      - no hard clash and >= 25 mm clearance to structure (incl. proposed openings), active ductwork, every "
      "other hydronic element, every existing support (Stage 3 does not test support vs support), reserved zones;")
    w("        no clevis / rod of one pipe touching another clamped pipe")
    w("")
    w(f"4. STRICT H7 RE-CHECK OF REV5 - {R['n_strict']} FINDINGS")
    w("   finding        issue          level quad element               span m  limit  location (x, y, z)            "
      "Stage 3 status")
    for f in R["strict_rows"]:
        w(f"   {f['id']:<14} {f['issue']:<14} {f['level']:<5} {f['quad']:<4} {f['element']:<21} {f['measured']:>6.3f}  "
          f"{f['limit']:>4.2f}   {fmt_xyz(f['point']):<29} {f['stage3']}")
    w("")
    w("5. CORRECTIONS - BEAM-MOUNTED CLEVIS HANGER SETS (REV6)")
    for h in R["hanger_rows"]:
        w(f"   {h['id']}  {h['level']} {h['quad']} ({QUAD_NAMES.get(h['quad'], '')})  resolves {', '.join(h['resolves'])}"
          f"  action {h['action']}")
        w(f"      beam {', '.join(h['beam'])}: soffit z {h['soffit']:.3f} m, anchor edge distance {h['edge']:.3f} m, "
          f"end distance {h['end']:.3f} m{' (beam end at column ' + ', '.join(h['end_column']) + ')' if h['end_column'] else ''}")
        w(f"      {len(h['lanes'])} rods ({', '.join(h['lanes'])}), clevis DN {h['dn']}, rod lengths "
          f"{', '.join(f'{x:.3f}' for x in h['rods'])} m; position {fmt_xyz(h['q0'])} ... {fmt_xyz(h['q1'])}")
        w(f"      failing span {h['before']:.3f} m -> {h['after'][0]:.3f} + {h['after'][1]:.3f} m (limit "
          f"{h['limit']:.2f} m); max rod load {h['load']:.3f} kN (unfactored)")
        w(f"      search: {h['search']['candidates']} positions, {h['search']['geometric_ok']} geometrically "
          f"feasible; rejections {json.dumps(h['search']['rejections'])}")
    if not R["hanger_rows"]:
        w("   none")
    w("")
    w("6. REV6 VALIDATION (Stage 3 rules H1-H9, H7 strict, plus Stage 3.1 checks)")
    w("   round  revision  scope                      elements  findings     H1    H2    H3    H4    H5    H6    H7    "
      "H8    H9  pairs")
    for r in R["rounds31"]:
        br = r["findings_by_rule"]
        w(f"   {r['round']:>5}  {r['revision']:>8}  {r['scope']:<26} {r['elements']:>8}  {r['findings_total']:>8}  " +
          "  ".join(f"{br.get(k, 0):>4}" for k in S3.RULES) + f"  {r.get('clash_pairs_tested') or '-':>5}")
    st = R["rev6_stats"]
    w(f"   connectivity {json.dumps(st['connectivity'])}")
    w(f"   flow balance {json.dumps(st['flow_balance'])}; equipment connections {json.dumps(st['equipment_connections'])}")
    w(f"   support spans checked {st['spans_checked']}; highest span / criterion ratio {st['max_ratio']}")
    s31 = st["s31"] or {}
    w(f"   Stage 3.1 checks (new hanger vs existing supports and vs the other clamped pipes): "
      f"{s31.get('neighbour_pairs_within_0_5m')} neighbouring pairs within 0.5 m, {s31.get('bbox_overlaps_bvh_tested')} "
      f"bounding-box overlaps tested exactly, {R['s31_clashes']} clashes;")
    w(f"      minimum clearance to existing supports {s31.get('min_clear_to_supports_m')} m, to the other clamped "
      f"pipes {s31.get('min_clear_to_other_clamped_pipes_m')} m (insulation surfaces)")
    w(f"   REV6 attempts {R['attempts']}; object-level re-check of the created Blender meshes: "
      f"{R['object_check']['summary']}")
    w("")
    w(f"7. INDEPENDENT GEOMETRIC CHECK - SUPPORT LOAD PATH - {lp['id']} {lp['status']}")
    w("   Not a Stage 3 rule: H7 counts a support by its position under the pipe. This check measures, on the saved")
    w("   meshes, whether each pipe actually bears on the support steel (insulation -> saddle -> channel / arm).")
    w(f"   Method: {lp['method']}.")
    w(f"   Result: {lp['summary']}.")
    w(f"   supports checked {lp['supports_checked']} (clevis and riser clamps enclose the pipe and are not part of this "
      f"check: {json.dumps(lp['support_types_skipped'])}); pipes {lp['pipes_checked']}")
    w(f"   gap > 1 mm {lp['pairs_gap_gt_1mm']} | > 5 mm {lp['pairs_gap_gt_5mm']} | > 10 mm {lp['pairs_gap_gt_10mm']} | "
      f"> 15 mm {lp['pairs_gap_gt_15mm']} | > 20 mm {lp['pairs_gap_gt_20mm']} | max {lp['max_gap_mm']} mm "
      f"({lp['max_gap_at']})")
    w(f"   supports with at least one pipe not in contact {lp['supports_with_gap']} of {lp['supports_checked']}; "
      f"pipes affected {lp['pipes_with_gap']} of {lp['pipes_checked']}")
    w("   support type                                                   contacts  gap>1mm  max mm")
    for t, v in lp["gaps_by_type"].items():
        w(f"   {t:<62} {v['pairs']:>8} {v['gap_gt_1mm']:>8} {v['max_gap_mm']:>7}")
    w(f"   by level (gaps > 1 mm): {json.dumps(lp['gaps_by_level'])}")
    w(f"   Cause: {lp['cause']}")
    w(f"   Effect: {lp['effect']}.")
    w(f"   Stage 3.1 hangers: {lp['stage3_1_hangers']}.")
    w("   Proposed correction (needs your decision; not applied - earlier stages and existing elements unchanged):")
    for o in lp["proposed_correction"]:
        w(f"      - {o}")
    w("   Per-support register: corrections JSON, observations[0].support_register.")
    w("")
    w("8. FINDINGS REGISTER REV0-REV6")
    w(f"   REV0 findings {C['findings_rev0']} (issues {C['issues_rev0']}) -> resolved {C['resolved_rev0']}, unresolved "
      f"{C['unresolved_rev0']}")
    w(f"   introduced in REV1..REV5 (Stage 3) {C['new_findings_stage3']}; detected by the strict H7 re-check (Stage 3.1) "
      f"{C['new_findings_stage3_1']}")
    w(f"   total {C['findings_total']}: RESOLVED {C['status_counts'].get('RESOLVED', 0)}, RESOLVED_PENDING_STRUCTURAL_"
      f"APPROVAL {C['status_counts'].get('RESOLVED_PENDING_STRUCTURAL_APPROVAL', 0)}, UNRESOLVED "
      f"{C['status_counts'].get('UNRESOLVED', 0)}")
    w(f"   final revision REV6: {C['findings_final']} open findings")
    w("")
    w("9. UNRESOLVED ISSUES")
    if R["unresolved_rows"]:
        for u in R["unresolved_rows"]:
            w(f"   {u['id']} {u['issue']} {u['level']} {u['element']}: {u['measured']} m (limit {u['limit']}) at "
              f"{fmt_xyz(u['point'])}")
            w(f"      reason: {u['reason']}")
    else:
        w("   none - every strict H7 finding is resolved; no finding of REV0-REV5 remains open.")
    w(f"   Open observation (not a finding of rules H1-H9): {lp['id']} support load path, see section 7.")
    w("")
    w("10. PROPOSED OPENINGS (Stage 3) - " + STATUS_OPENINGS)
    w(f"   Status unchanged by Stage 3.1: {C['proposed_openings']} openings in riser walls, NOT approved "
      f"({STATUS_OPENINGS_UK}). The {C['resolved_pending_approval']} findings they resolve remain")
    w("   RESOLVED_PENDING_STRUCTURAL_APPROVAL; if an opening is rejected those findings re-open.")
    for o in R["openings"]:
        w(f"   {o['id']:<11} {o['object']:<36} {o['size']} m at {fmt_xyz(o['centre'])}  approved: {o['approved']}")
    w("   Implemented as reversible Boolean modifiers HBC_S3_BWO_* (Stage 1 mesh data unchanged); cutters hidden in "
      "HYD_93_BUILDERS_WORK_PROPOSED.")
    w("")
    w("11. FIXINGS TO BE CONFIRMED (not a structural modification)")
    w(f"   The {R['n_rods']} M10 anchors of the new hangers are post-installed into the soffits of the grid-line "
      "beams, next to the beam-column joints.")
    w(f"   Max unfactored load per rod {R['max_load']:.3f} kN (indicative M10 rod capacity {ROD_CAPACITY_KN} kN, anchor "
      f"design load {ANCHOR_CAPACITY_KN} kN at small edge distance).")
    w("   To be confirmed in the support / anchor submittal: anchor product and embedment, edge distance to the "
      "beam sides, rebar scan before drilling, structural engineer's acceptance of fixings in the beam end zones.")
    w("")
    w("12. QUANTITIES (REV6) AND CHANGE AGAINST REV5")
    for k, v in R["qdelta"].items():
        if v["delta"]:
            w(f"   {k:<30} REV5 {v['REV5']:>10}   REV6 {v['REV6']:>10}   delta {v['delta']:+}")
    hq = R["hq"]
    w(f"   beam-mounted hanger sets {hq['hanger_sets']}, clevis hangers {hq['clevis_hangers']}, M10 rods "
      f"{hq['m10_rods']} ({hq['rod_length_total_m']} m), M10 anchors {hq['m10_anchors']}, fixing plates "
      f"{hq['fixing_plates_60x60x6']}, nuts {hq['nuts']}")
    w(f"   by level {json.dumps(hq['by_level'])}; clevis sizes {json.dumps(hq['clevis_by_dn'])}")
    w("   Unchanged: pipework, fittings, valves, fan coil units, plant, insulation, loads, hydraulics.")
    w("")
    w("13. ISSUE MARKERS AND DEFAULT VISIBILITY (clean renders)")
    w(f"   Stage 3.1 markers: {COLL31['OPEN']} (red, REV5 strict findings) {R['markers']['open']} objects; "
      f"{COLL31['RESOLVED']} (green) {R['markers']['resolved']}; {COLL31['UNRESOLVED']} (red) "
      f"{R['markers']['unresolved']}")
    w("   Every marker collection is kept and excluded from the view layer by default (enable it for the presentation):")
    for k, v in R["visibility"].items():
        w(f"      {k:<36} excluded: {v['before']} -> {v['after']}")
    w("   HYD_94_ISSUES_UNRESOLVED holds the Stage 3 REV5 state (history); the green Stage 3.1 markers supersede it.")
    w("")
    it = R["integrity"]
    w("14. MODEL INTEGRITY (all earlier stages, incl. Stage 3)")
    w(f"   intact: {it['intact']} | objects checked {it['objects_checked']} | modified {len(it['objects_modified'])} | "
      f"missing {len(it['objects_missing'])} | text blocks changed {len(it['texts_changed'])} | materials changed "
      f"{len(it['materials_changed'])} | collections changed {len(it['collections_changed'])}")
    w(f"   world / render settings changed: {it['world_changed']} / {it['render_settings_changed']}; scene camera "
      f"{it['scene_camera']['after']} (unchanged); duplicate names {len(it['duplicate_names'])}")
    w(f"   by request (item 7): view-layer exclusion of {len(it['visibility_changes_by_request'])} marker collections; "
      f"scene HBC_Stage {it['scene_stage']['before']} -> {it['scene_stage']['after']}")
    w(f"   Stage 3.1 adds {it['stage3_1_objects']} objects ({R['n_hangers']} hangers, {sum(R['markers'].values())} "
      f"markers, {it['stage3_1_cameras']} camera) and {len(TXT31)} text blocks; Stage 3 text blocks are unchanged.")
    w(f"   Re-run: a previous Stage 3.1 run is rolled back first; the baseline digest after the rollback must equal the "
      f"first run's ({it['baseline_digest'][:16]}).")
    w("")
    w("15. VIEWS AND LOCAL RENDERS (not rendered in this run)")
    for v in R["views"]:
        w(f"   {v['camera']:<38} view '{v['view']}' ({v['mode']}) -> {v['file']}")
    w("   Render locally without rebuilding (all issue markers hidden, single-floor views isolate L03):")
    w(f"     blender -b {DEFAULT_OUT} -P horizon_bc_stage3_1_heating_cooling_corrections.py -- --render-only")
    w("     optional: --samples 128 --res 3840x2160 --views floor_L03,s31_hanger_L03   (--dry-run lists visibility only)")
    w("")
    w("16. LIMITATIONS")
    w("   - Demonstration model generated by an AI-assisted script; hanger geometry is schematic (LOD 300-350).")
    w("   - Rod and anchor loads are unfactored dead loads of the clamped pipes (pipe, water, insulation); no seismic,")
    w("     thermal-movement or dynamic loads; capacities are indicative manufacturer values.")
    w("   - Anchor positions are checked against the beam geometry only (edge / end distance, flat soffit); "
      "reinforcement, cover and cracked-concrete design are for the structural engineer.")
    w("   - Spans are measured on pipe centre lines between support points projected on each pipe (Stage 3 method).")
    w(f"   - Stage 3 supports omit packers / pipe shoes under smaller pipes ({lp['id']}, section 7): the pipes are "
      "drawn at a common axis elevation.")
    w("   - Plumbing, fire protection and electrical systems are NOT modelled (reserved zones only) - next stages.")
    w(bar)
    w("")
    w("APPENDIX A - STAGE 3 VALIDATION REPORT (historical, REV0-REV5, unchanged)")
    w(sub)
    return "\n".join(L) + "\n" + s3_report


# =============================================================================
# 10. ARGUMENTS AND MAIN
# =============================================================================
def parse_args(argv):
    a = {"in": None, "out": None, "reports": None, "s3": None, "render_only": False, "samples": None, "res": None,
         "views": None, "dry_run": False}
    if argv is None:
        argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    i = 0
    while i < len(argv):
        k = argv[i]
        if k in ("--in", "--out", "--reports", "--s3", "--samples", "--res", "--views") and i + 1 < len(argv):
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
            pass                        # accepted for symmetry with Stage 3: this script never renders while building
        i += 1
    return a


def main(argv=None):
    global S3
    t_start = time.time()
    a = parse_args(argv)
    if a["render_only"]:
        return render_only31(a)
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    S3, s3_path, s3_sha = load_stage3(a["s3"])
    sc = bpy.context.scene
    TX = S3.TXT
    if any(t not in bpy.data.texts for t in (TX["elements"], TX["corrections"], TX["quantities"], TX["report"])) or \
            bpy.data.collections.get(S3.ROOT) is None:
        raise RuntimeError("Stage 3 model not found: open HORIZON_BC_STAGE_03.blend (or a Stage 3.1 file) or pass --in")
    span_src = inspect.getsource(S3.Validator.span_check)
    tol_in_code = "lim + 0.05" in span_src
    rolled = rollback31()
    bpy.context.view_layer.update()
    stage_now = sc.get("HBC_Stage")
    if not (isinstance(stage_now, (int, float)) and abs(float(stage_now) - 3.0) < 1e-6):
        raise RuntimeError(f"scene HBC_Stage = {stage_now} after rollback (expected 3.0 - Stage 3 model)")
    log(f"Stage 3.1 start ({'previous Stage 3.1 run rolled back' if rolled else 'fresh'}); Blender "
        f"{bpy.app.version_string}; Stage 3 script {s3_path}")
    log(f"Stage 3 H7 tolerance in code: {tol_in_code}")
    before = snapshot31()
    baseline = snapshot_digest(before)
    log(f"baseline snapshot: {before['counts']} ({before['seconds']} s), digest {baseline[:16]}")
    meta3 = json.loads(bpy.data.texts[TX["elements"]].as_string(), object_pairs_hook=OrderedDict)
    J3 = json.loads(bpy.data.texts[TX["corrections"]].as_string(), object_pairs_hook=OrderedDict)
    Q3_text = bpy.data.texts[TX["quantities"]].as_string()
    s3_report = bpy.data.texts[TX["report"]].as_string()
    Validator31 = make_validator31()

    # ------------------------------------------------------------------ reproduce Stage 3
    site = S3.Site()
    loads = S3.compute_loads(site)
    root, C3 = S3.build_collections(site)            # all exist: nothing is created or re-linked
    M = material_lookup()
    obs = S3.Obstacles()
    n1, nh = obs.build()
    log(f"obstacles: {n1} Stage 1 objects, {nh} active HVAC objects")
    bwo0 = bwo_state()
    hist = S3.revision_loop(site, obs, loads, C3, M, lambda m: log("stage 3 " + m.replace("[HYD] ", "")))
    bwo1 = bwo_state()
    hf = hist[-1]
    gf, v5 = hf["g"], hf["v"]
    ids, nxt, orderf = stage3_ids(hist)
    Q5 = S3.compute_quantities(gf, loads, ids, hf["revision"])
    rep = reproduce(hist, ids, orderf, meta3, J3, Q3_text, Q5, bwo0, bwo1)
    log(f"reproduction: ok={rep['ok']} (elements {rep['elements_regenerated']}, mismatches {rep['element_mismatches']}, "
        f"rounds {rep['validation_rounds_match']}, quantities {rep['quantities_match']}, openings "
        f"{rep['proposed_openings_state_identical']})")
    if not rep["ok"]:
        raise RuntimeError("Stage 3 could not be reproduced exactly - Stage 3.1 not applied: " + json.dumps(rep)[:2000])

    # ------------------------------------------------------------------ strict H7 at REV5
    vt = Validator31(gf, obs, tol=S3_H7_TOL)
    Ft = vt.supports_only()
    F3h7 = [f for f in hf["F"] if f["rule"] == "H7"]
    tol_reproduced = sorted(map(h7_key, Ft)) == sorted(map(h7_key, F3h7)) and len(hf["F"]) == len(F3h7)
    vs5 = Validator31(gf, obs, tol=H7_TOL)
    F5s = vs5.supports_only()
    log(f"REV5 H7 with the Stage 3 tolerance: {len(Ft)} findings (reproduces Stage 3: {tol_reproduced}); strict: "
        f"{len(F5s)} findings over {vs5.n_spans} spans")
    phase0 = {sp.key: (S3.phase_key(sp), sp.draw) for sp in hist[0]["g"].specs}
    F5s.sort(key=lambda f: (S3.lvl_rank(f.get("level") or "RF"), {"W": 0, "E": 1}.get(f.get("wing"), 2),
                            phase0.get(f["element"], ((99, 0), gf.by_key[f["element"]].draw)), f["element"]))
    s3f = {}                                                    # Stage 3 finding of the same element (UNRESOLVED H7)
    for fr in J3["findings"]:
        if fr["rule"] == "H7" and fr["status"] == "UNRESOLVED" and fr.get("element_final"):
            s3f[fr["element_final"]] = fr
    s3_issue = {i["id"]: i for i in J3["issues"]}

    # ------------------------------------------------------------------ hanger search and REV6
    planner = HangerPlanner(gf, v5.geo, obs)
    rejected = set()
    blocked = set()                       # findings whose every tried position caused new REV6 findings
    rounds_log = []
    attempt = 0
    while True:
        attempt += 1
        plans, search, unres = [], {}, {}
        for i, f in enumerate(F5s):
            done = next((p for p in plans if covers(p, f)), None)
            if done:
                done.setdefault("resolves_idx", []).append(i)
                search[i] = {"covered_by_hanger_of_finding": done["resolves_idx"][0]}
                continue
            if i in blocked:
                search[i] = {"candidates": 0, "geometric_ok": 0, "rejections": {
                    f"positions tried in {MAX_ROUNDS_31} REV6 attempts caused new findings": 1}}
                unres[i] = search[i]
                continue
            p, info = planner.plan(f, rejected)
            search[i] = info
            if p is None:
                unres[i] = info
                continue
            p["resolves_idx"] = [i]
            plans.append(p)
        plans.sort(key=lambda p: (S3.lvl_rank(p["level"]), {"W": 0, "E": 1}[p["wing"]], S3.QUADS.index(p["quad"]),
                                  p["s"]))
        for p in plans:
            p["resolves_keys"] = [F5s[i]["element"] for i in p["resolves_idx"]]
        g6 = S3.generate(site, hf["design"], obs, loads)
        if [sp.key for sp in g6.specs] != [sp.key for sp in gf.specs]:
            raise RuntimeError("REV6 base generation differs from REV5")
        add_hangers(g6, plans)
        v6 = Validator31(g6, obs, tol=H7_TOL)
        F6 = v6.run_all()
        s31k = set(g6.s31_keys)
        bad = [f for f in F6 if f["element"] in s31k or f.get("other") in s31k]
        h7left = [f for f in F6 if f["rule"] == "H7" and any(f.get("run") == ln["run"] for p in plans for ln in p["lanes"])]
        rounds_log.append({"attempt": attempt, "hangers": len(plans), "findings": len(F6),
                           "findings_by_rule": v6.stats["by_rule"], "involving_new_hangers": len(bad),
                           "h7_on_corrected_runs": len(h7left)})
        log(f"REV6 attempt {attempt}: {len(plans)} hangers, findings {v6.stats['by_rule']}, involving new hangers "
            f"{len(bad)}")
        if not bad and not h7left:
            break
        if attempt >= MAX_ROUNDS_31 + 2:
            raise RuntimeError("REV6 did not converge - nothing saved")
        culprits = []
        for f in bad:
            for k in (f["element"], f.get("other")):
                if k in s31k:
                    culprits.append(g6.s31_plans[k])
        for f in h7left:
            culprits += [p for p in plans if any(ln["run"] == f.get("run") for ln in p["lanes"])]
        for p in culprits:
            rejected.add((p["run"], p["s"]))
            if attempt >= MAX_ROUNDS_31:          # give up on these findings: they stay UNRESOLVED
                blocked.update(p["resolves_idx"])

    # ------------------------------------------------------------------ IDs, objects, records
    total3 = len(meta3["elements"])
    hspecs = sorted([g6.by_key[k] for k in g6.s31_keys], key=lambda sp: (S3.phase_key(sp), sp.draw))
    ids6 = dict(ids)
    for j, sp in enumerate(hspecs, 1):
        ids6[sp.key] = S3.make_id(sp, nxt + j)
    levels = sorted({sp.level for sp in hspecs}, key=S3.lvl_rank)
    C = build_collections31([site.code(i) for i in site.occ])
    hobj, hrecs = {}, []
    for j, sp in enumerate(hspecs, 1):
        geo = S3.Geo()
        sp.build(geo)
        eid = ids6[sp.key]
        name = f"HYD_S31_BeamHanger_{eid}"
        bb = S3.bbox_of(geo.v)
        ob = make_object31(name, geo, [M[k] for k in sp.mats], C[("HANG", sp.level)])
        rec = S3.element_record(g6, sp, eid, ids6, total3 + j, total3 + len(hspecs), "REV6", "added", None, name, bb)
        rec["draw_t"] = 1.0
        rec["phase"] = 31
        rec["stage"] = 3.1
        rec["s31_step"] = j
        rec["s31_t"] = round(j / len(hspecs), 5)
        for k, v in (("HYD_id", eid), ("HYD_key", sp.key), ("HYD_class", sp.cls), ("HYD_type", sp.typ),
                     ("HYD_system", sp.sys), ("HYD_level", sp.level), ("HYD_wing", sp.wing), ("HYD_network", sp.net),
                     ("HYD_size", sp.size), ("HYD_rev", "REV6"), ("HYD_change", "added"),
                     ("HYD_draw_order", total3 + j), ("HYD_draw_t", 1.0), ("HYD_s31_step", j),
                     ("HYD_cad_layer", rec["cad_layer"]), ("BIM_Category", sp.cls)):
            ob[k] = v
        ob["HYD_Path"] = json.dumps(rec["path"])
        ob["HYD_beam"] = ", ".join(sp.extra["beam"])
        hobj[sp.key] = ob
        hrecs.append(rec)
    log(f"objects: {len(hobj)} beam-mounted hanger sets (IDs {ids6[hspecs[0].key] if hspecs else '-'} .. "
        f"{ids6[hspecs[-1].key] if hspecs else '-'})")

    # ------------------------------------------------------------------ object-level re-check of the created meshes
    obj_check = object_level_check(hobj, g6, obs, ids6, meta3)
    log(f"object-level re-check: {obj_check['summary']}")

    # ------------------------------------------------------------------ findings, issues, actions, markers
    F6_open = list(F6)
    by_elem6 = defaultdict(list)
    for f in F6_open:
        by_elem6[f["element"]].append(f)
    plan_of = {}
    for p in plans:
        for i in p["resolves_idx"]:
            plan_of[i] = p
    new_issue = OrderedDict()
    strict_rows, f31 = [], []
    detect0 = max(fr["detect_order"] for fr in J3["findings"])
    n_new = 0
    for i, f in enumerate(F5s):
        eid = ids[f["element"]]
        fr3 = s3f.get(eid)
        p = plan_of.get(i)
        still = any(x["rule"] == "H7" and x.get("run") == f["run"] and x.get("span")
                    and x["span"][0] < f["span"][1] - 1e-6 and x["span"][1] > f["span"][0] + 1e-6 for x in F6_open)
        status = "RESOLVED" if (p is not None and not still) else "UNRESOLVED"
        if fr3:
            fid, iss = fr3["id"], fr3["issue"]
        else:
            n_new += 1
            fid = f"S31-F-{n_new:03d}"
            ik = (f.get("level"), f.get("wing"))
            if ik not in new_issue:
                new_issue[ik] = {"id": f"S31-ISS-{len(new_issue) + 1:03d}", "findings": []}
            new_issue[ik]["findings"].append(fid)
            iss = new_issue[ik]["id"]
        f31.append({"i": i, "f": f, "fid": fid, "issue": iss, "eid": eid, "stage3": fr3, "plan": p, "status": status})
        strict_rows.append({"id": fid, "issue": iss, "level": f.get("level"), "quad": f["run"].split("|")[0],
                            "element": eid, "measured": f["measured"], "limit": f["limit"], "point": f["point"],
                            "stage3": (fr3["status"] + " (Stage 3)") if fr3 else "accepted by the Stage 3 tolerance"})
    # actions (one per hanger)
    hid = {sp.key: ids6[sp.key] for sp in hspecs}
    actions31 = []
    for n, p in enumerate(sorted(plans, key=lambda p: [sp.key for sp in hspecs].index(p["key"])), 1):
        p["action"] = f"S31-A{n:03d}"
    fid_of_idx = {x["i"]: x["fid"] for x in f31}
    for p in sorted(plans, key=lambda p: p["action"]):
        actions31.append(OrderedDict(
            id=p["action"], round=len(hist) + 1, stage=3.1, detected_in="REV5", applied_in="REV6", kind="beam_hanger",
            title=f"Beam-mounted clevis hanger set {hid[p['key']]} on {', '.join(sorted({ln['beam'] for ln in p['lanes']}))}"
                  f" ({p['level']} {p['quad']}, CHW return corner by the column)",
            parameters=OrderedDict(hanger_id=hid[p["key"]], hanger_key=p["key"], run=p["run"], along_m=p["s"],
                                   position=S3.rnd(p["lanes"][0]["q"]), held_lanes=[ln["sys"] for ln in p["lanes"]],
                                   beam=sorted({ln["beam"] for ln in p["lanes"]}),
                                   rod_lengths_m=[round(rod_length(ln), 3) for ln in p["lanes"]],
                                   anchor_edge_distance_m=p["edge_min"], span_before_m=p["measured_before"],
                                   sub_spans_m=p["sub_spans"], limit_m=p["limit"]),
            findings=[fid_of_idx[i] for i in p["resolves_idx"]], requires_structural_approval=False,
            fixing_confirmation="post-installed M10 anchors in the beam soffit - confirm in the anchor submittal"))
    # markers (per issue, Stage 3 style)
    issues31 = OrderedDict()
    for x in f31:
        issues31.setdefault(x["issue"], []).append(x)
    markers = {"open": 0, "resolved": 0, "unresolved": 0}
    marker_names = {}
    for iss, xs in issues31.items():
        f0 = xs[0]["f"]
        props = {"HYD_issue": iss, "HYD_rule": "H7", "HYD_level": f0.get("level"), "HYD_findings": ",".join(x["fid"] for x in xs)}
        boxes = [S3.rnd(S3.finding_bbox(gf, vs5, x["f"])) for x in xs]
        for x, bb in zip(xs, boxes):
            x["bbox"] = bb
        nm = marker31(f"HYD_S31_ISSUE_{iss}_OPEN_REV5", boxes, M["MK_OPEN"], C["OPEN"],
                      dict(props, HYD_marker="open_rev5_strict", HYD_status="OPEN", HYD_detected_in="REV5"))
        markers["open"] += 1
        res = [x for x in xs if x["status"] == "RESOLVED"]
        un = [x for x in xs if x["status"] != "RESOLVED"]
        nm_r = nm_u = None
        if res:
            nm_r = marker31(f"HYD_S31_ISSUE_{iss}_RESOLVED_REV6", [x["bbox"] for x in res], M["MK_OK"], C["RESOLVED"],
                            dict(props, HYD_marker="resolved_rev6", HYD_status="RESOLVED"))
            markers["resolved"] += 1
        if un:
            nm_u = marker31(f"HYD_S31_ISSUE_{iss}_UNRESOLVED_REV6", [x["bbox"] for x in un], M["MK_OPEN"],
                            C["UNRESOLVED"], dict(props, HYD_marker="unresolved_rev6", HYD_status="UNRESOLVED"))
            markers["unresolved"] += 1
        for x in xs:
            x["marker_open"] = nm
            x["marker_final"] = nm_r if x["status"] == "RESOLVED" else nm_u
        marker_names[iss] = {"open": nm, "resolved": nm_r, "unresolved": nm_u}
    for sp, rec in zip(hspecs, hrecs):
        p = g6.s31_plans[sp.key]
        fids = [fid_of_idx[i] for i in p["resolves_idx"]]
        isss = sorted({x["issue"] for x in f31 if x["i"] in p["resolves_idx"]})
        hobj[sp.key]["HYD_s31_resolves"] = ",".join(fids)
        hobj[sp.key]["HYD_issues"] = ",".join(isss)
        rec["issues"] = isss
        rec["data"]["resolves_findings"] = fids

    # ------------------------------------------------------------------ detail camera, visibility
    cam, cam_info = detail_camera(site, C, obs, hobj, plans)
    vis_prev = OrderedDict()
    vl = bpy.context.view_layer.layer_collection
    for name in marker_collections():
        lc = S3.find_lc(vl, name)
        vis_prev[name] = bool(lc.exclude)
    for name in list(vis_prev) + [COLL31[k] for k in ("OPEN", "RESOLVED", "UNRESOLVED")]:
        S3.set_exclude(name, True)
    sc["HBC_S31_prev_visibility"] = json.dumps(vis_prev)
    sc["HBC_S31_prev_stage"] = stage_now
    visibility = OrderedDict((k, {"before": v, "after": True}) for k, v in vis_prev.items())
    for k in ("OPEN", "RESOLVED", "UNRESOLVED"):
        visibility[COLL31[k]] = {"before": None, "after": True}

    # ------------------------------------------------------------------ quantities
    Q6 = S3.compute_quantities(g6, loads, ids6, "REV6")
    rods31 = sum(len(p["lanes"]) for p in plans)
    rods5 = Q5["supports"]["hanger_rods"]
    Q6["supports"]["hanger_rods"] = rods5 + rods31
    Q6["summary"]["hanger_rods"] = rods5 + rods31
    Q6["stage"] = 3.1
    Q6["title"] = "Heating and cooling (hydronic) quantities - Stage 3.1 (REV6)"
    for b in Q6["builders_work"]:
        b["status"] = STATUS_OPENINGS
        b["status_uk"] = STATUS_OPENINGS_UK
        b["approved"] = False
    rl = [round(rod_length(ln), 3) for p in plans for ln in p["lanes"]]
    loads31 = {p["key"]: rod_loads(p, v6) for p in plans}
    max_load = max([x["load_kN"] for v in loads31.values() for x in v], default=0.0)
    hq = OrderedDict(
        hanger_sets=len(plans), clevis_hangers=rods31, m10_rods=rods31, rod_length_total_m=round(sum(rl), 3),
        rod_lengths_m={"min": min(rl, default=0), "max": max(rl, default=0)}, m10_anchors=rods31,
        fixing_plates_60x60x6=rods31, nuts=3 * rods31,
        by_level=OrderedDict((lv, sum(1 for p in plans if p["level"] == lv)) for lv in levels),
        by_wing=OrderedDict((w_, sum(1 for p in plans if p["wing"] == w_)) for w_ in ("W", "E")),
        clevis_by_dn=OrderedDict((f"DN{d}", sum(1 for p in plans for ln in p["lanes"] if ln["dn"] == d))
                                 for d in sorted({ln["dn"] for p in plans for ln in p["lanes"]})),
        max_rod_load_kN=round(max_load, 4), rod_capacity_kN_indicative=ROD_CAPACITY_KN,
        note="hanger_rods in summary / supports = Stage 3 count + one rod per clamped pipe of the Stage 3.1 sets")
    Q6["stage3_1_changes"] = hq
    qdelta = OrderedDict()
    for k in Q6["summary"]:
        a5, a6 = Q5["summary"].get(k), Q6["summary"][k]
        qdelta[k] = {"REV5": a5, "REV6": a6,
                     "delta": round(a6 - a5, 2) if isinstance(a5, (int, float)) and isinstance(a6, (int, float)) else None}
    Q6["quantity_delta_REV5_REV6"] = qdelta

    # ------------------------------------------------------------------ elements JSON
    meta = OrderedDict()
    for k, v in meta3.items():
        if k == "elements":
            continue
        meta[k] = v
    meta["stage"] = 3.1
    meta["revision"] = "REV6"
    meta["revision_stage3"] = "REV5"
    meta["title"] = "Heating and cooling (hydronic) elements - Stage 3.1 (REV6)"
    meta["stage3_1_note"] = ("Stage 3 records (REV5) unchanged except the added key 's31' on the pipes of the strict H7 "
                             "findings; Stage 3.1 elements appended with draw_order after the last Stage 3 element, "
                             "draw_t 1.0, phase 31 and s31_step / s31_t for the correction sequence "
                             "(red marker -> hanger -> green marker)")
    meta["phases"] = list(meta3["phases"]) + [OrderedDict(
        phase=31, name="Stage 3.1 corrections: beam-mounted clevis hanger sets (strict H7)",
        first_draw_order=total3 + 1, elements=len(hrecs), last_draw_order=total3 + len(hrecs), draw_t=[1.0, 1.0])]
    nets = OrderedDict((k, list(v)) for k, v in meta3["networks"].items())
    for r in hrecs:
        nets.setdefault(r["network"], []).append(r["id"])
    meta["networks"] = nets
    elems = []
    s31_by_eid = defaultdict(lambda: {"findings": [], "issues": [], "resolved_by": []})
    for x in f31:
        e = s31_by_eid[x["eid"]]
        e["findings"].append(x["fid"])
        if x["issue"] not in e["issues"]:
            e["issues"].append(x["issue"])
        if x["plan"] is not None and x["status"] == "RESOLVED":
            e["resolved_by"].append(hid[x["plan"]["key"]])
    for r in meta3["elements"]:
        if r["id"] in s31_by_eid:
            r = OrderedDict(r)
            r["s31"] = s31_by_eid[r["id"]]
        elems.append(r)
    meta["elements"] = elems + hrecs

    # ------------------------------------------------------------------ independent check: support load path
    load_path = load_path_check(meta)
    log(f"support load-path check (independent, saved meshes): {load_path['summary']} - "
        f"{'OPEN observation ' + load_path['id'] if load_path['pairs_gap_gt_1mm'] else 'no gaps'}")

    # ------------------------------------------------------------------ corrections JSON
    findings = []
    upd = {x["stage3"]["id"]: x for x in f31 if x["stage3"]}
    for fr in J3["findings"]:
        fr = OrderedDict(fr)
        x = upd.get(fr["id"])
        if x:
            fr["status_stage3"] = fr["status"]
            fr["note_stage3"] = fr.get("note")
            fr["marker_final_stage3"] = fr.get("marker_final")
            fr["measured_rev5_strict"] = x["f"]["measured"]
            fr["status"] = x["status"]
            fr["marker_open_s31"] = x["marker_open"]
            fr["marker_final"] = x["marker_final"]
            if x["status"] == "RESOLVED":
                fr["resolved_in"] = "REV6"
                fr["resolved_stage"] = 3.1
                fr["actions"] = list(fr.get("actions") or []) + [x["plan"]["action"]]
                fr["sub_spans_rev6"] = x["plan"]["sub_spans"]
                fr["note"] = (f"Stage 3.1: beam-mounted clevis hanger set {hid[x['plan']['key']]} added; spans "
                              f"{x['plan']['sub_spans'][0]} + {x['plan']['sub_spans'][1]} m (limit {x['f']['limit']} m)")
            else:
                fr["note"] = "Stage 3.1: no beam-mounted hanger position met every condition - see stage3_1.search"
        findings.append(fr)
    for x in f31:
        if x["stage3"]:
            continue
        f = x["f"]
        bb = x["bbox"]
        p = x["plan"]
        n_new_d = detect0 + int(x["fid"].split("-")[-1])
        findings.append(OrderedDict(
            id=x["fid"], issue=x["issue"], detect_order=n_new_d, rule="H7", element=x["eid"], element_key=f["element"],
            type=f.get("type"), level=f.get("level"), wing=f.get("wing"), network=f.get("network"), clash=None,
            other=None, other_kind=None, measured=f["measured"], limit=f["limit"], unit="m",
            detail="strict H7 re-check (Stage 3 tolerance of +0.05 m removed)", point=f["point"], bbox=bb,
            circle_rev0=None, circle_detected=S3.circle_2d(bb, f.get("level") or "RF"), status=x["status"],
            detected_in="REV5", detected_stage=3.1, resolved_in="REV6" if x["status"] == "RESOLVED" else None,
            resolved_stage=3.1 if x["status"] == "RESOLVED" else None,
            actions=[p["action"]] if (p is not None and x["status"] == "RESOLVED") else [],
            note=(f"Stage 3.1: beam-mounted clevis hanger set {hid[p['key']]} added; spans {p['sub_spans'][0]} + "
                  f"{p['sub_spans'][1]} m (limit {f['limit']} m)") if (p is not None and x["status"] == "RESOLVED")
            else "Stage 3.1: no beam-mounted hanger position met every condition - see stage3_1.search",
            marker_rev0=None, marker_open_s31=x["marker_open"], marker_final=x["marker_final"],
            sub_spans_rev6=p["sub_spans"] if p is not None else None))
    issues = []
    fid_status = {fr["id"]: fr["status"] for fr in findings}
    for iss in J3["issues"]:
        iss = OrderedDict(iss)
        if iss["id"] in marker_names:
            st = [fid_status[x] for x in iss["findings"]]
            iss["status_stage3"] = iss["status"]
            iss["counts_stage3"] = iss.get("counts")
            iss["status"] = ("UNRESOLVED" if "UNRESOLVED" in st else
                             "RESOLVED_PENDING_STRUCTURAL_APPROVAL" if "RESOLVED_PENDING_STRUCTURAL_APPROVAL" in st
                             else "RESOLVED")
            iss["counts"] = {s: st.count(s) for s in sorted(set(st))}
            iss["resolved_stage"] = 3.1 if iss["status"] != "UNRESOLVED" else None
            iss["marker_open_s31"] = marker_names[iss["id"]]["open"]
            iss["marker_resolved_s31"] = marker_names[iss["id"]]["resolved"]
            iss["marker_unresolved_s31"] = marker_names[iss["id"]]["unresolved"]
            iss["worst_measured_final_stage3"] = iss.get("worst_measured_final")
            un = [x["f"]["measured"] for x in f31 if x["issue"] == iss["id"] and x["status"] != "RESOLVED"]
            iss["worst_measured_final"] = max(un) if un else None
        issues.append(iss)
    for (lvl, wing), ni in new_issue.items():
        xs = [x for x in f31 if x["issue"] == ni["id"]]
        st = [x["status"] for x in xs]
        issues.append(OrderedDict(
            id=ni["id"], rule="H7", rule_name=S3.RULES["H7"]["name"], level=lvl, wing=wing, subject="CHW",
            findings=ni["findings"], introduced="REV5", introduced_stage=3.1,
            detected_by="strict H7 re-check (Stage 3 tolerance removed)",
            status="UNRESOLVED" if "UNRESOLVED" in st else "RESOLVED", counts={s: st.count(s) for s in sorted(set(st))},
            worst_measured=max(x["f"]["measured"] for x in xs), limit=xs[0]["f"]["limit"], unit="m",
            worst_measured_final=max([x["f"]["measured"] for x in xs if x["status"] != "RESOLVED"], default=None),
            title=f"{lvl} {wing}: {len(xs)} x Support spacing - CHW (strict re-check)",
            marker_open_s31=marker_names[ni["id"]]["open"], marker_resolved_s31=marker_names[ni["id"]]["resolved"],
            marker_unresolved_s31=marker_names[ni["id"]]["unresolved"]))
    st_all = defaultdict(int)
    for fr in findings:
        st_all[fr["status"]] += 1
    rev0f = [fr for fr in findings if fr["detected_in"] == "REV0"]
    n_s31_new = sum(1 for x in f31 if not x["stage3"])
    c3 = J3["counters"]
    unresolved_rows = [{"id": x["fid"], "issue": x["issue"], "level": x["f"].get("level"), "element": x["eid"],
                        "measured": x["f"]["measured"], "limit": x["f"]["limit"], "point": x["f"]["point"],
                        "reason": json.dumps((search.get(x["i"]) or {}).get("rejections", {}))}
                       for x in f31 if x["status"] != "RESOLVED"]
    n_res31 = sum(1 for x in f31 if x["status"] == "RESOLVED")
    rounds31 = [
        OrderedDict(round=len(hist) + 1, revision="REV5", stage=3.1, scope="H7 strict re-check", elements=len(gf.specs),
                    findings_total=len(F5s), findings_by_rule=OrderedDict((k, len(F5s) if k == "H7" else 0)
                                                                          for k in S3.RULES),
                    clash_pairs_tested=None, actions=len(plans), actions_by_kind={"beam_hanger": len(plans)},
                    support_spans_checked=vs5.n_spans,
                    note="other rules unchanged from Stage 3 REV5 (0 findings); only the H7 tolerance differs"),
        OrderedDict(round=len(hist) + 2, revision="REV6", stage=3.1, scope="all rules H1-H9, H7 strict",
                    elements=len(g6.specs), findings_total=len(F6), findings_by_rule=v6.stats["by_rule"],
                    clash_pairs_tested=v6.stats.get("clash_pairs_tested"), actions=0, actions_by_kind={},
                    connectivity=v6.stats.get("connectivity"), flow_balance=v6.stats.get("flow_balance"),
                    equipment_connections=v6.stats.get("equipment_connections"),
                    support_runs_checked=v6.stats.get("support_runs_checked"), support_spans_checked=v6.n_spans,
                    s31_checks=v6.stats.get("s31_checks"),
                    reserve_zones=v6.stats.get("reserve_zones"), attempts=attempt, seconds=v6.stats.get("seconds"))]
    counters = OrderedDict(
        validation_rounds=c3["validation_rounds"] + 2, final_revision="REV6", stage=3.1,
        findings_rev0=len(rev0f), findings_by_rule_rev0=c3["findings_by_rule_rev0"], issues_rev0=c3["issues_rev0"],
        issues_total=len(issues),
        resolved_rev0=sum(1 for fr in rev0f if fr["status"].startswith("RESOLVED")),
        unresolved_rev0=sum(1 for fr in rev0f if fr["status"] == "UNRESOLVED"),
        new_findings=len(findings) - len(rev0f), new_findings_stage3=c3["new_findings"], new_findings_stage3_1=n_s31_new,
        new_resolved=sum(1 for fr in findings if fr["detected_in"] != "REV0" and fr["status"].startswith("RESOLVED")),
        new_unresolved=sum(1 for fr in findings if fr["detected_in"] != "REV0" and fr["status"] == "UNRESOLVED"),
        findings_total=len(findings),
        resolved=st_all["RESOLVED"] + st_all["RESOLVED_PENDING_STRUCTURAL_APPROVAL"],
        resolved_pending_approval=st_all["RESOLVED_PENDING_STRUCTURAL_APPROVAL"], unresolved=st_all["UNRESOLVED"],
        status_counts=dict(sorted(st_all.items())),
        findings_final=len(F6), findings_by_rule_final=v6.stats["by_rule"],
        h7_strict_findings_rev5=len(F5s), h7_strict_resolved=n_res31, h7_strict_unresolved=len(F5s) - n_res31,
        corrections_applied=c3["corrections_applied"] + len(plans), corrections_applied_stage3_1=len(plans),
        proposed_openings=c3["proposed_openings"], proposed_openings_approved=0,
        elements=total3 + len(hrecs), elements_rev0=c3["elements_rev0"], elements_added_stage3_1=len(hrecs),
        pipe_length_m=Q6["summary"]["pipe_length_m"], heating_pipe_length_m=Q6["summary"]["heating_pipe_length_m"],
        chilled_water_pipe_length_m=Q6["summary"]["chilled_water_pipe_length_m"], fittings=Q6["summary"]["fittings"],
        valves_and_accessories=Q6["summary"]["valves_and_accessories"], fan_coil_units=Q6["summary"]["fan_coil_units"],
        plant_equipment=Q6["summary"]["plant_equipment"], supports=Q6["summary"]["supports"],
        hanger_rods=Q6["summary"]["hanger_rods"], cooling_design_kW=c3["cooling_design_kW"],
        heating_design_kW=c3["heating_design_kW"],
        observations_open=1 if load_path["pairs_gap_gt_1mm"] else 0,
        load_path_pairs=load_path["pairs"], load_path_gaps_gt_1mm=load_path["pairs_gap_gt_1mm"],
        load_path_max_gap_mm=load_path["max_gap_mm"])
    openings = []
    for b in J3["builders_work_revisions"]:
        for k, box in enumerate(b["openings"], 1):
            openings.append(OrderedDict(
                id=f"{b['id']}-{k}" if len(b["openings"]) > 1 else b["id"], object=b["object"], modifier=b["modifier"],
                cutter_object=b["cutter_object"], box=box,
                size=" x ".join(f"{box[j + 3] - box[j]:.2f}" for j in range(3)),
                centre=[round((box[j] + box[j + 3]) / 2, 3) for j in range(3)], status=STATUS_OPENINGS,
                status_uk=STATUS_OPENINGS_UK, approved=False, approved_by=None, approval_date=None,
                findings=b.get("findings", []), issues=b.get("issues", [])))
    bwo_rev = []
    for b in J3["builders_work_revisions"]:
        b = OrderedDict(b)
        b["status_stage3"] = b["status"]
        b["status"] = STATUS_OPENINGS
        b["status_uk"] = STATUS_OPENINGS_UK
        b["approved"] = False
        bwo_rev.append(b)

    # ------------------------------------------------------------------ integrity
    hrows = []
    for sp in hspecs:
        p = g6.s31_plans[sp.key]
        hrows.append({"id": hid[sp.key], "level": p["level"], "quad": p["quad"], "action": p["action"],
                      "resolves": [fid_of_idx[i] for i in p["resolves_idx"]], "beam": sp.extra["beam"],
                      "soffit": sp.extra["beam_soffit_z"], "edge": sp.extra["anchor_edge_distance_m"],
                      "end": sp.extra["anchor_end_distance_m"], "end_column": sp.extra["end_column"],
                      "lanes": sp.extra["held_lanes"], "dn": sp.extra["clevis_dn"], "rods": sp.extra["rod_lengths_m"],
                      "q0": p["lanes"][0]["q"], "q1": p["lanes"][-1]["q"], "before": p["measured_before"],
                      "after": p["sub_spans"], "limit": p["limit"],
                      "load": max(x["load_kN"] for x in loads31[p["key"]]), "search": search[p["resolves_idx"][0]]})
    sc["HBC_Stage"] = STAGE
    after = snapshot31()
    allowed = set(vis_prev)
    integ = compare31(before, after, allowed)
    integ["baseline_digest"] = baseline
    integ["stage3_1_objects"] = len(own31_objects())
    integ["stage3_1_cameras"] = 1 if cam else 0
    integ["stage1_objects"] = len(bpy.data.collections[S3.STAGE1_ROOT].all_objects)
    integ["bwo_modifiers"] = sum(1 for ob in bpy.data.objects for m in ob.modifiers if m.name.startswith(S3.BWO_PREFIX))
    integ["bwo_cutters"] = len(bpy.data.collections[S3.COLL["BWO"]].objects)
    log(f"integrity: intact={integ['intact']} ({integ['objects_checked']} objects; visibility by request "
        f"{len(integ['visibility_changes_by_request'])}; snapshot {after['seconds']} s)")

    # ------------------------------------------------------------------ outputs
    run = OrderedDict(date=time.strftime("%Y-%m-%d %H:%M"),
                      script=os.path.basename(__file__) if "__file__" in globals() else
                      "horizon_bc_stage3_1_heating_cooling_corrections.py",
                      stage3_script=os.path.basename(s3_path), stage3_script_sha1=s3_sha, blender=bpy.app.version_string,
                      input=os.path.basename(bpy.data.filepath), rolled_back_previous_stage3_1=rolled, seconds=None)
    views = [{"camera": ob.name, "view": k, "mode": ob.get("HYD_view_mode", "-"),
              "file": (ob.get("HYD_render_file", "-") or "-").replace("HBC_S3_", "HBC_S31_")}
             for k, ob in collect_cams().items()]
    run["seconds"] = round(time.time() - t_start, 1)
    R = OrderedDict(run=run, counters=counters, reproduction=rep, tol_reproduced=tol_reproduced, n_strict=len(F5s),
                    n_s3_unresolved=sum(1 for x in f31 if x["stage3"]), n_hangers=len(plans), n_rods=rods31,
                    rev6_total=len(F6), rev6_by_rule=v6.stats["by_rule"], n_resolved31=n_res31,
                    n_unresolved31=len(F5s) - n_res31, strict_rows=strict_rows, hanger_rows=hrows, rounds31=rounds31,
                    rev6_stats={"connectivity": v6.stats.get("connectivity"), "flow_balance": v6.stats.get("flow_balance"),
                                "equipment_connections": v6.stats.get("equipment_connections"),
                                "spans_checked": v6.n_spans,
                                "max_ratio": f"{v6.max_ratio[0]:.3f} ({v6.max_ratio[2]} m / {v6.max_ratio[3]} m, "
                                             f"{v6.max_ratio[1]})",
                                "s31": v6.stats.get("s31_checks")},
                    attempts=attempt, object_check=obj_check, load_path=load_path,
                    s31_clashes=sum(1 for f in F6 if "Stage 3.1 check" in str(f.get("detail", ""))), unresolved_rows=unresolved_rows, openings=openings,
                    max_load=max_load, qdelta=qdelta, hq=hq, markers=markers, visibility=visibility, integrity=integ,
                    views=views)
    J = OrderedDict()
    J["project"] = "HORIZON BUSINESS CENTER"
    J["stage"] = 3.1
    J["title"] = "Heating and cooling (hydronic) design validation and corrections - Stage 3.1 final corrections"
    J["units"] = J3.get("units")
    J["disclaimer"] = S3.DISCLAIMER
    J["run"] = run
    J["run_stage3"] = J3["run"]
    J["revisions"] = list(J3["revisions"]) + [OrderedDict(
        rev=6, label="REV6", stage=3.1, elements=len(g6.specs),
        source="Stage 3.1: REV5 + beam-mounted clevis hanger sets for the strict H7 findings",
        elements_text=TXT31["elements"], quantities_text=TXT31["quantities"])]
    rules = OrderedDict((k, OrderedDict(v)) for k, v in J3["rules"].items())
    rules["H7"]["criterion_application"] = "Stage 3.1: applied exactly as written (tolerance 0)"
    rules["H7"]["stage3_tolerance"] = (f"Stage 3 code accepted spans up to criterion + {S3_H7_TOL} m "
                                       "(Validator.span_check 'b - a > lim + 0.05'); not documented in Stage 3; "
                                       "removed in Stage 3.1 (stricter)")
    J["rules"] = rules
    J["rules_stage3_1"] = OrderedDict(
        hanger_acceptance=[f"both sub-spans <= H7 criterion", f"clevis on straight pipe, >= {NODE_MARGIN} m clear of "
                           "fittings / valves / elbows", "first surface above each rod = horizontal beam soffit",
                           f"anchor edge distance >= {ANCHOR_EDGE_MIN} m (free edge), >= {ANCHOR_END_MIN} m "
                           "(beam end framing into a column)", "fixing plate 60x60 fully on the soffit",
                           f"rod length {ROD_MIN}-{ROD_MAX} m", "no hard clash, >= 25 mm clearance to structure, "
                           "ductwork, hydronic elements, existing supports and reserved zones",
                           "no clevis / rod of one pipe touching another clamped pipe"],
        extra_checks_rev6=["new hanger vs existing supports (hard / soft)", "clevis / rod vs neighbouring clamped "
                           "lanes (hard)", "object-level BVH re-check of the created meshes",
                           "support load path: air gap between insulation and support steel (independent, all "
                           "supports; reported as an observation, not a Stage 3 rule)"])
    J["validation_rounds"] = list(J3["validation_rounds"]) + rounds31
    J["counters"] = counters
    J["counters_stage3"] = c3
    J["issues"] = issues
    J["findings"] = findings
    J["actions"] = list(J3["actions"]) + actions31
    J["builders_work_revisions"] = bwo_rev
    J["proposed_openings"] = OrderedDict(count=len(openings), approved=0, status=STATUS_OPENINGS,
                                         status_uk=STATUS_OPENINGS_UK, register=openings,
                                         note="Stage 3 proposals unchanged by Stage 3.1; findings resolved by them stay "
                                              "RESOLVED_PENDING_STRUCTURAL_APPROVAL until approved")
    J["observations"] = [load_path]
    ec = OrderedDict(J3["element_changes"])
    ec["stage3_1"] = OrderedDict(added=[r["id"] for r in hrecs], modified=[], removed=[],
                                 note="existing elements unchanged; hangers added as new elements (IDs continue the "
                                      "Stage 3 sequence)")
    J["element_changes"] = ec
    qc = OrderedDict()
    for k, v in qdelta.items():
        q0 = J3["quantity_changes"]["summary"].get(k, {}).get("REV0")
        qc[k] = {"REV0": q0, "REV5": v["REV5"], "REV6": v["REV6"], "delta_REV5_REV6": v["delta"]}
    J["quantity_changes"] = {"summary": qc}
    J["integrity"] = integ
    J["integrity_stage3"] = J3["integrity"]
    ad = OrderedDict(J3["animation_data"])
    ad["marker_collections"] = OrderedDict(list(ad["marker_collections"].items()) + [
        ("open_rev5_stage3_1", COLL31["OPEN"]), ("resolved_rev6_stage3_1", COLL31["RESOLVED"]),
        ("unresolved_rev6_stage3_1", COLL31["UNRESOLVED"])])
    ad["default_visibility"] = OrderedDict((k, {"excluded": True}) for k in visibility)
    ad["default_visibility_note"] = ("all marker collections are excluded from the view layer by default (clean "
                                     "renders); enable them for the issue animation")
    ad["status_counts"] = dict(sorted(st_all.items()))
    ad["findings_timeline"] = list(ad.get("findings_timeline", [])) + [
        {"round": r["round"], "revision": r["revision"], "stage": 3.1, "findings": r["findings_total"],
         "by_rule": r["findings_by_rule"]} for r in rounds31]
    seq = []
    for j, sp in enumerate(hspecs, 1):
        p = g6.s31_plans[sp.key]
        xs = [x for x in f31 if x["i"] in p["resolves_idx"]]
        seq.append(OrderedDict(step=j, t=round(j / max(1, len(hspecs)), 5), level=p["level"], quadrant=p["quad"],
                               findings=[x["fid"] for x in xs], issues=sorted({x["issue"] for x in xs}),
                               marker_open=xs[0]["marker_open"], hanger_id=hid[sp.key], hanger_object=hobj[sp.key].name,
                               marker_resolved=xs[0]["marker_final"], focus_point=S3.rnd(p["lanes"][0]["q"]),
                               action=p["action"]))
    ad["stage3_1"] = OrderedDict(
        note="after the Stage 3 sequence (REV0..REV5): show the REV5 strict-H7 red markers (HYD_95), then per step "
             "draw the hanger set and switch its marker to green (HYD_96); unresolved stay red (HYD_97)",
        detect_order=[x["fid"] for x in f31], sequence=seq, camera=cam.name if cam else None,
        draw_order_first=total3 + 1, counters_after=OrderedDict(supports=counters["supports"],
                                                                hanger_rods=counters["hanger_rods"],
                                                                findings_final=counters["findings_final"],
                                                                unresolved=counters["unresolved"]))
    ad["cameras"] = OrderedDict(list(ad.get("cameras", {}).items()) + ([("s31_hanger_L03", cam.name)] if cam else []))
    ad["renders"] = []
    J["animation_data"] = ad
    J["stage3_1"] = OrderedDict(
        criteria_change=rules["H7"]["stage3_tolerance"], tolerance_in_stage3_code=tol_in_code,
        reproduction=rep, stage3_tolerance_reproduces_stage3=tol_reproduced,
        rev5_strict_findings=strict_rows, hangers=[OrderedDict(
            id=hid[p["key"]], key=p["key"], level=p["level"], quadrant=p["quad"], wing=p["wing"], run=p["run"],
            along_m=p["s"], beam_axis=p["beam_axis"], t=p["t"], all_lanes_held=p["all_lanes"],
            lanes=[OrderedDict((k, v) for k, v in ln.items()) for ln in p["lanes"]],
            rod_lengths_m=[round(rod_length(ln), 3) for ln in p["lanes"]], rod_loads=loads31[p["key"]],
            sub_spans_m=p["sub_spans"], span_before_m=p["measured_before"], limit_m=p["limit"],
            lanes_not_held=p["skipped"], resolves=[fid_of_idx[i] for i in p["resolves_idx"]], action=p["action"])
            for p in sorted(plans, key=lambda p: p["action"])],
        search={x["fid"]: search.get(x["i"]) for x in f31}, rev6_attempts=rounds_log,
        object_level_check=obj_check, detail_camera=cam_info,
        load_path_check=OrderedDict((k, load_path[k]) for k in ("id", "status", "summary", "decision")),
        unresolved=unresolved_rows,
        anchor_note=("post-installed M10 anchors into the beam soffits next to the beam-column joints - a fixing, not "
                     "a structural modification; confirm anchor product, embedment and edge distance, rebar scan "
                     "before drilling, structural engineer's acceptance of fixings in the beam end zones"))
    texts = OrderedDict()
    texts["elements"] = S3.elements_json(meta)
    texts["quantities"] = json.dumps(Q6, indent=1) + "\n"
    texts["corrections"] = json.dumps(J, indent=1) + "\n"
    texts["report"] = report31(R, s3_report)
    for k, body in texts.items():
        t = bpy.data.texts.get(TXT31[k]) or bpy.data.texts.new(TXT31[k])
        t.from_string(body)
    sc["HBC_Stage"] = STAGE
    sc["HBC_S31_Elements"] = total3 + len(hrecs)
    sc["HBC_S31_Hangers"] = len(hrecs)
    sc["HBC_S31_Findings_Strict_REV5"] = len(F5s)
    sc["HBC_S31_Unresolved"] = counters["unresolved"]
    sc["HBC_S31_Observations_Open"] = counters["observations_open"]
    sc["HBC_S31_Baseline"] = baseline

    out = a["out"]
    if out is None and bpy.app.background:
        base = os.path.dirname(bpy.data.filepath) if bpy.data.filepath else os.getcwd()
        out = os.path.join(base, DEFAULT_OUT)
    base_dir = os.path.dirname(os.path.abspath(out)) if out else (os.path.dirname(bpy.data.filepath) or os.getcwd())
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base_dir, REPORT_DIR)
    if out:
        arch = os.path.join(rep_dir, ARCHIVE_DIR)
        os.makedirs(arch, exist_ok=True)
        for k in ("elements", "quantities", "corrections", "report"):          # Stage 3 versions (REV5) kept
            with open(os.path.join(arch, TX[k]), "w", encoding="utf-8") as fh:
                fh.write(bpy.data.texts[TX[k]].as_string())
        for k, body in texts.items():
            with open(os.path.join(base_dir, OUT_FILES[k]), "w", encoding="utf-8") as fh:
                fh.write(body)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(out))
        log(f"saved {out}")
    log(f"done in {time.time() - t_start:.1f} s: strict H7 findings {len(F5s)}, hangers {len(plans)}, resolved "
        f"{n_res31}, unresolved (all findings) {counters['unresolved']}, REV6 findings {len(F6)}")
    return R


# =============================================================================
# 11. OBJECT-LEVEL RE-CHECK OF THE CREATED HANGER MESHES
# =============================================================================
def object_level_check(hobj, g6, obs, ids6, meta3):
    """Independent of the generator geometry: the Blender meshes of the new hangers against the evaluated
    Stage 1 objects, active ductwork and every Stage 3 hydronic object (superseded REV0, markers and
    cutters excluded). Allowed contacts: the fixing plate face on its own beam soffit and the clevis bands
    around the pipes they clamp. Anything else is reported."""
    t0 = time.time()
    rec_by_obj = {e["object"]: e for e in meta3["elements"] if e.get("object")}
    skip_colls = {S3.COLL[k] for k in ("REV0", "OPEN", "RESOLVED", "BWO", "UNRESOLVED", "VIEW")}
    hyd = []
    root = bpy.data.collections[S3.ROOT]
    for c in [root] + list(root.children_recursive):
        if c.name in skip_colls or c.name in coll31_names():
            continue
        for ob in c.objects:
            if ob.type == "MESH" and ob.name in rec_by_obj:
                hyd.append(ob)
    items = []
    for ob in hyd:
        vs, ps = S3.mesh_world(ob, evaluated=False)
        if ps:
            items.append((ob.name, "HYD", S3.bbox_of(vs), BVHTree.FromPolygons(vs, ps)))
    gh = S3.GridHash(2.0)
    for i, it in enumerate(items):
        gh.insert(i, it[2])
    res = OrderedDict()
    problems = 0
    for key, ob in hobj.items():
        plan = g6.s31_plans[key]
        held_runs = {ln["run"] for ln in plan["lanes"]}
        beams = {ln["beam"] for ln in plan["lanes"]}
        soffits = {ln["soffit"] for ln in plan["lanes"]}
        vs, ps = S3.mesh_world(ob, evaluated=False)
        bb = S3.bbox_of(vs)
        bvh = BVHTree.FromPolygons(vs, ps)
        hits = []
        cand = [(n, k, b, t) for n, k, b, t, c in obs.query(bb, 0.002)] + [items[i] for i in sorted(gh.query(bb))]
        for name, kind, obb, obvh in cand:
            if not S3.aabb_hit(bb, obb, 0.002):
                continue
            pairs = bvh.overlap(obvh)
            if not pairs:
                continue
            if kind == "S1" and name in beams:
                zs = max(soffits)
                bad = [p for p in pairs if any(vs[v][2] > zs + 2e-4 for v in ps[p[0]])]
                if not bad:
                    continue                                    # contact only in the soffit plane (plate on its beam)
                hits.append(f"{name} (S1, hanger above the soffit plane = inside the beam)")
                continue
            if kind == "HYD":
                rk = rec_by_obj[name]["key"]
                if S3.run_of(rk) in held_runs:
                    continue                                    # clevis band around a clamped pipe
            hits.append(f"{name} ({kind})")
        res[ob.name] = hits
        problems += len(hits)
    return OrderedDict(objects=len(hobj), hydronic_objects_indexed=len(items), problems=problems,
                       detail={k: v for k, v in res.items() if v}, seconds=round(time.time() - t0, 1),
                       summary=f"{len(hobj)} hanger objects, {problems} unexpected contacts")


# =============================================================================
# 12. INDEPENDENT GEOMETRIC CHECK - SUPPORT LOAD PATH (pipe -> saddle -> channel)
# =============================================================================
LP_GAP = 0.001          # air between insulation and support steel counted as a gap above 1 mm
LP_REACH = 0.06         # support steel must lie within 60 mm under the insulation to belong to the pipe
LP_SKIP_TYPES = ("Clevis", "Riser")      # bands / clamps enclose the pipe: load path continuous by construction


def _tri_bvh(ob):
    me = ob.data
    me.calc_loop_triangles()
    mw = ob.matrix_world
    vs = [mw @ v.co for v in me.vertices]
    tris = [tuple(t.vertices) for t in me.loop_triangles]
    if not tris:
        return None
    mats = [t.material_index for t in me.loop_triangles]
    lo = [min(v[i] for v in vs) for i in range(3)]
    hi = [max(v[i] for v in vs) for i in range(3)]
    return BVHTree.FromPolygons(vs, tris), mats, lo, hi


def _air_to_steel(bvh, mats, x, y, z0):
    """Vertical scan down from z0: air (m) crossed before the first solid of material slot 0 (support steel:
    channel, arm, post); saddles / plates (slot 1) count as solid. None if no steel within reach."""
    down = Vector((0.0, 0.0, -1.0))
    z, last, air, outside = z0, z0, 0.0, True
    for _ in range(16):
        h = bvh.ray_cast(Vector((x, y, z)), down, LP_REACH + 0.05)
        if h[0] is None:
            return None
        if h[1].z > 0:                       # entering a solid from above
            if outside:
                air += last - h[0].z
            if mats[h[2]] == 0:
                return air
            outside = False
        else:                                # leaving a solid downwards
            if outside and mats[h[2]] == 0:
                return air                   # coplanar contact: already inside the steel
            outside, last = True, h[0].z
        z = h[0].z - 1e-6
    return None


def load_path_check(meta):
    """Every active pipe support that carries pipes on steel (trapeze, wall / parapet bracket, roof and header
    stands) against every horizontal pipe crossing it: vertical air gap between the insulation underside and the
    support steel, measured on the saved Blender meshes. Not a Stage 3 rule (H7 counts supports by position)."""
    t0 = time.time()
    skip_colls = {S3.COLL[k] for k in ("REV0", "OPEN", "RESOLVED", "BWO", "UNRESOLVED", "VIEW")}

    def active(ob):
        return ob is not None and not any(c.name in skip_colls for c in ob.users_collection)

    sups, typ_skip = [], Counter()
    for e in meta["elements"]:
        if e["class"] != "Pipe Support":
            continue
        ob = bpy.data.objects.get(e.get("object") or "")
        if not active(ob):
            continue
        if (e.get("type") or "").startswith(LP_SKIP_TYPES):
            typ_skip[e["type"]] += 1
            continue
        b = _tri_bvh(ob)
        if b:
            sups.append((e, ) + b)
    gh = S3.GridHash(2.0)
    for i, s in enumerate(sups):
        gh.insert(i, tuple(s[3]) + tuple(s[4]))
    pairs, pipes_seen = [], set()
    up = Vector((0.0, 0.0, -1.0))
    for e in meta["elements"]:
        if e["class"] != "Pipe" or len(e.get("path") or []) != 2:
            continue
        ob = bpy.data.objects.get(e.get("object") or "")
        if not active(ob):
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
            se, bvh, mats, lo, hi = sups[i]
            c = Vector([(lo[k] + hi[k]) / 2 for k in range(3)])
            s = (c - a).dot(d) / d.length_squared
            if not 0.0 <= s <= 1.0:
                continue
            p = a + d * s
            if not (lo[0] - 1e-3 <= p.x <= hi[0] + 1e-3 and lo[1] - 1e-3 <= p.y <= hi[1] + 1e-3 and lo[2] < p.z):
                continue
            if pb is None:
                pb = _tri_bvh(ob)[0]
            best = None
            for off in (-0.02, 0.0, 0.02):
                q = p + u * off
                z, zb = q.z + 1e-4, None
                for _ in range(8):                         # insulation underside = last crossing below the axis
                    h = pb.ray_cast(Vector((q.x, q.y, z)), up, 0.3)
                    if h[0] is None:
                        break
                    zb, z = h[0].z, h[0].z - 1e-6
                if zb is None:
                    continue
                g = _air_to_steel(bvh, mats, q.x, q.y, zb)
                if g is not None and (best is None or g < best):
                    best = g
            if best is None or best > LP_REACH:
                continue
            pairs.append((round(best, 4), e, se))
            pipes_seen.add(e["id"])
    gaps = [x for x in pairs if x[0] > LP_GAP]
    by_type = OrderedDict()
    for t in sorted({x[2]["type"] for x in pairs}):
        xs = [x[0] for x in pairs if x[2]["type"] == t]
        by_type[t] = OrderedDict(pairs=len(xs), gap_gt_1mm=sum(1 for g in xs if g > LP_GAP),
                                 max_gap_mm=round(max(xs) * 1000, 1))
    by_level = Counter(x[2].get("level") or "-" for x in gaps)
    sup_reg = defaultdict(list)
    for x in pairs:
        sup_reg[x[2]["id"]].append(x[0])
    worst = sorted(gaps, key=lambda x: -x[0])[:15]
    register = OrderedDict()
    for sid in sorted(sup_reg):
        gl = sup_reg[sid]
        ng = sum(1 for g in gl if g > LP_GAP)
        if ng:
            register[sid] = f"{ng} of {len(gl)} pipes, max {max(gl) * 1000:.1f} mm"
    mx = worst[0] if worst else None
    out = OrderedDict(
        id="S31-OBS-001", status="OPEN", status_uk="відкрите - потрібне ваше рішення",
        category="support load path - packers / saddle heights not modelled (Stage 3 support geometry)",
        rule="independent geometric check (not a Stage 3 rule; H7 counts supports by position)",
        detected_in="REV6 - Stage 3.1 independent check of the saved meshes",
        method=(f"vertical ray scan under each pipe at each support it crosses: air between the insulation underside "
                f"and the first support steel (channel / arm / post); saddles count as solid; gap > {LP_GAP * 1000:.0f} "
                f"mm reported; steel farther than {LP_REACH * 1000:.0f} mm below = another bundle's support, ignored"),
        supports_checked=len({x[2]["id"] for x in pairs}), support_types_skipped=dict(typ_skip),
        pipes_checked=len(pipes_seen), pairs=len(pairs), pairs_in_contact=len(pairs) - len(gaps),
        pairs_gap_gt_1mm=len(gaps), pairs_gap_gt_5mm=sum(1 for x in gaps if x[0] > 0.005),
        pairs_gap_gt_10mm=sum(1 for x in gaps if x[0] > 0.010), pairs_gap_gt_15mm=sum(1 for x in gaps if x[0] > 0.015),
        pairs_gap_gt_20mm=sum(1 for x in gaps if x[0] > 0.020),
        max_gap_mm=round(mx[0] * 1000, 1) if mx else 0.0,
        max_gap_at=f"{mx[1]['id']} ({mx[1]['key']}) on {mx[2]['id']} ({mx[2]['type']})" if mx else None,
        supports_with_gap=len(register), pipes_with_gap=len({x[1]["id"] for x in gaps}),
        gaps_by_type=by_type, gaps_by_level=dict(sorted(by_level.items())),
        worst=[OrderedDict(gap_mm=round(g * 1000, 1), pipe=e["id"], pipe_key=e["key"], dn=e.get("dn"),
                           support=s["id"], support_type=s["type"]) for g, e, s in worst],
        cause=("Stage 3 trapezes, wall / parapet brackets and roof stands carry all pipes of a bundle at a common axis "
               "elevation: the channel / arm is set 5 mm below the insulation of the largest pipe of the bundle and "
               "each pipe has a 5 mm saddle at the outer radius of the largest size of its run. Smaller pipes, and "
               "pipes downstream of a reducer, are therefore not in contact with the support steel: the packer / "
               "pipe shoe that fills the difference in outer radius is not modelled. Single-post roof stands have "
               "a 5 mm clearance by design."),
        effect=("model detail / visual (visible gaps in close-up views); no effect on pipe sizes, routes, flows, "
                "support positions (H7), loads or support quantities"),
        stage3_1_hangers=("the 24 beam-mounted clevis hangers enclose the insulation of each held pipe (band radius "
                          "= insulation radius + 4 mm, Stage 3 clevis convention) - no gap"),
        proposed_correction=[
            "A (recommended): add galvanised packers / pipe shoes as new elements - between channel and saddle, and "
            "between saddle and insulation where the saddle is sized for a larger pipe - existing elements unchanged",
            "B: re-level the pipes to a common bottom-of-insulation elevation on each support - changes pipe geometry "
            "and requires a full re-validation"],
        decision=("not applied in Stage 3.1 (instruction 9: earlier stages, engineering data and existing elements "
                  "unchanged) - awaiting your decision"),
        support_register=register, seconds=round(time.time() - t0, 1))
    out["summary"] = (f"{out['pairs']} support-pipe contacts on {out['supports_checked']} supports: "
                      f"{out['pairs_in_contact']} in contact, {out['pairs_gap_gt_1mm']} with an air gap > 1 mm "
                      f"(> 10 mm: {out['pairs_gap_gt_10mm']}, max {out['max_gap_mm']} mm)")
    return out


if __name__ == "__main__":
    main()
