"""
HORIZON BUSINESS CENTER - STAGE 08 - VERIFIED STATISTICS FOR THE ANIMATION
==========================================================================
AI-assisted conceptual BIM/MEP visualization. NOT construction documentation, not certified.

Reads HORIZON_BC_STAGE_07.blend (read only - never saved) and the stage reports embedded in it,
makes one extraction pass over the active model objects and cross-checks every published value
against the stage records. Writes HBC_Stage8_Reports/HBC_Stage8_Statistics.json for Stage 09.

* Active = objects carrying a Stage 07 HBC_VIS_GROUP other than HELPERS (superseded REV objects,
  issue markers, builder's-work cutters, reserved zones, cameras and route curves are excluded).
* Lengths are straight-run centrelines from the element records (fittings counted, not measured).
* Physical clashes = hard intersections (H3 HARD, H11, HVAC clash findings); engineering remarks
  (velocity, spacing, venting, load path, soft clearance) are counted separately. Resolved pairs
  are re-tested on the final meshes (BVH overlap); open pairs are reported, never hidden.

Run (Blender 5.3.1, background, no save):
    blender -b HORIZON_BC_STAGE_07.blend -P horizon_bc_stage8_statistics.py -- [--reports <dir>]
"""

import importlib
import json
import math
import os
import sys
import time
from collections import Counter, OrderedDict, defaultdict

import bpy
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
p5 = importlib.import_module("horizon_bc_stage5_fire_protection")
p4 = p5.p4

REPORT_DIR, OUT = "HBC_Stage8_Reports", "HBC_Stage8_Statistics.json"
DISCLAIMER = ("AI-assisted conceptual visualization model - NOT for construction and not certified. Values are "
              "model quantities for a presentation, not a bill of quantities.")
SYSTEMS = OrderedDict([("MEP_HVAC", "HVAC (air)"), ("MEP_HYDRONIC", "Heating and cooling (hydronic)"),
                       ("MEP_PLUMBING", "Plumbing and drainage"), ("MEP_FIRE", "Fire protection"),
                       ("MEP_ELECTRICAL", "Electrical")])
NON_ENGINEERING = {"Architectural Context"}  # Stage 04 IPS boxing panels
TXT = {"hvac_q": "HBC_HVAC_Quantities.json", "hvac_c": "HBC_HVAC_Corrections.json",
       "hyd_q": "HBC_S33_HeatingCooling_Quantities.json", "hyd_c": "HBC_S33_HeatingCooling_Corrections.json",
       "plb_q": "HBC_Plumbing_Quantities.json", "fp_q": "HBC_FireProtection_Quantities.json",
       "el_q": "HBC_Electrical_Quantities.json", "design": "HBC_DesignData.json"}
REPO_COPY = {"hyd_q": "HBC_HeatingCooling_Quantities.json", "hyd_c": "HBC_HeatingCooling_Corrections.json",
             "plb_q": "HBC_Stage4_Reports/HBC_Plumbing_Quantities.json",
             "fp_q": "HBC_Stage5_Reports/HBC_FireProtection_Quantities.json",
             "el_q": "HBC_Stage6_Reports/HBC_Electrical_Quantities.json"}
LEN_TOL = 0.05  # m, per system: rounding of per-element lengths
REVISION = ("REV1: clash pairs and proposed openings separated; element record files checked; Stage 3.3 subtotal "
            "difference explained")
ELEMENT_FILES = (("MEP_HYDRONIC", "HBC_HeatingCooling_Elements.json", "class"),
                 ("MEP_PLUMBING", "HBC_Stage4_Reports/HBC_Plumbing_Elements.json", "category"),
                 ("MEP_FIRE", "HBC_Stage5_Reports/HBC_FireProtection_Elements.json", "category"),
                 ("MEP_ELECTRICAL", "HBC_Stage6_Reports/HBC_Electrical_Elements.json", "category"))
NOT_ELEMENT = ("Coordination Zone", "Architectural Context")  # plus builder's-work proposals


def record_check(superseded_hyd, model):
    """Unique engineering IDs in the stage element files (repo copies) against the active model count."""
    out = OrderedDict()
    for g, rel, field in ELEMENT_FILES:
        p = os.path.join(HERE, rel)
        if not os.path.isfile(p):
            continue
        with open(p, encoding="utf-8") as fh:
            el = json.load(fh)["elements"]
        eng = {e["id"] for e in el if e[field] not in NOT_ELEMENT and not e[field].startswith("Builder")}
        sup = superseded_hyd if g == "MEP_HYDRONIC" else 0
        out[g] = OrderedDict([("file", rel), ("records", len(el)), ("unique_engineering_ids", len(eng)),
                              ("superseded_in_file", sup), ("active_records", len(eng) - sup),
                              ("matches_model", len(eng) - sup == model[g])])
    return out


# =============================================================================
# 1. HELPERS
# =============================================================================
def text_json(name):
    return json.loads(bpy.data.texts[name].as_string())


def km(v):
    return f"{v / 1000:.1f}"


def thousands(v):
    return f"{round(v):,}"


def metric(key, label, raw, unit, source, model=None, tol=0.0, display=None, display_unit=None, note=None,
           uncertain=None, display_fn=None):
    status = "SOURCE_ONLY" if model is None else "VERIFIED" if abs(raw - model) <= tol + 1e-9 else "DISCREPANCY"
    if status == "DISCREPANCY" and display_fn and display_fn(raw) == display_fn(model) \
            and abs(raw - model) <= 0.001 * abs(raw):
        status = "VERIFIED_AT_DISPLAY_PRECISION"
    m = OrderedDict([("key", key), ("label", label), ("raw_value", round(raw, 2) if isinstance(raw, float) else raw),
                     ("unit", unit), ("display_value", display if display is not None else thousands(raw)),
                     ("display_unit", display_unit if display_unit is not None else unit), ("source", source),
                     ("model_value", round(model, 2) if isinstance(model, float) else model),
                     ("status", status)])
    if uncertain:
        m["uncertain"] = uncertain
    m["publish"] = status in ("VERIFIED", "VERIFIED_AT_DISPLAY_PRECISION") and not uncertain
    m["publish_raw_value"] = status == "VERIFIED" and not uncertain
    if note:
        m["note"] = note
    return m


def path_len(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:], strict=False))


# =============================================================================
# 2. ONE PASS OVER THE ACTIVE MODEL
# =============================================================================
def record(ob, g):
    if g == "MEP_HVAC":
        return (ob.get("HVAC_id"), ob.get("HVAC_class"), ob.get("HVAC_type"), ob.get("HVAC_system"),
                float(ob.get("HVAC_length_m") or 0.0))
    if g == "MEP_HYDRONIC":
        cls = ob.get("HYD_class")
        L = path_len(json.loads(ob["HYD_Path"])) if cls == "Pipe" and ob.get("HYD_Path") else 0.0
        return ob.get("HYD_id"), cls, ob.get("HYD_type"), ob.get("HYD_system"), L
    return (ob.get("BIM_ID"), ob.get("BIM_Category"), ob.get("BIM_Type"), ob.get("BIM_System"),
            float(ob.get("BIM_Length_m") or 0.0))


def scan():
    S = {g: {"objects": 0, "elements": 0, "meshes": set(), "cat": Counter(), "type": Counter(),
             "len_cat_sys": defaultdict(float), "len_type": defaultdict(float), "levels": Counter()}
         for g in SYSTEMS}
    ids, active, arch = Counter(), {}, Counter()
    for ob in bpy.data.objects:
        g = ob.get("HBC_VIS_GROUP")
        if not g or g == "HELPERS":
            continue
        active[ob.name] = ob
        if g not in S:
            arch[g] += 1
            continue
        i, cat, typ, sysc, L = record(ob, g)
        s = S[g]
        s["objects"] += 1
        if ob.data is not None:
            s["meshes"].add(ob.data.name)
        s["cat"][cat] += 1
        s["type"][f"{cat} | {typ}"] += 1
        s["len_cat_sys"][(cat, sysc)] += L
        s["len_type"][typ] += L
        if cat not in NON_ENGINEERING:
            s["elements"] += 1
            s["levels"][ob.get("HBC_VIS_LEVEL")] += 1
            ids[i] += 1
    for s in S.values():
        s["meshes"] = len(s["meshes"])
    return S, ids, active, arch


# =============================================================================
# 3. ISSUES AND PHYSICAL CLASHES (documented records, re-tested on the final meshes)
# =============================================================================
def rule_name(rules, r):
    v = rules.get(r, r)
    return v.get("name", r) if isinstance(v, dict) else str(v)


def resolve(active, by_id, ref):
    if not ref:
        return None
    if ref in active:
        return active[ref]
    return by_id.get(ref) or by_id.get(ref.rsplit("_", 1)[-1])


def overlap(a, b, cache):
    def tree(ob):
        if ob.name not in cache:
            vs, ts = p5.mesh_world(ob)
            cache[ob.name] = BVHTree.FromPolygons(vs, ts) if ts else None
        return cache[ob.name]

    ta, tb = tree(a), tree(b)
    return bool(ta and tb and ta.overlap(tb))


def clash_records(hvac_c, hyd_c):
    """Unified finding list: (system, id, rule, rule name, element, other, physical?, status)."""
    out = []
    rules = hvac_c.get("rules", {})
    for f in hvac_c["findings"]:
        name = rule_name(rules, f["rule"])
        phys = ("clash" in name.lower() or "intersect" in name.lower()) and f.get("clash", "HARD") != "SOFT" \
            and not (f.get("measured") or 0) > 0
        st = f.get("status_rev1") or f.get("status") or "?"
        out.append(("HVAC", f["id"], f["rule"], name, f.get("element"), f.get("other") or f.get("obstacle"), phys, st))
    rules = hyd_c["rules"]
    for f in hyd_c["findings"]:
        name = rule_name(rules, f["rule"])
        phys = (f["rule"] == "H3" and f.get("clash") == "HARD") or f["rule"] == "H11"
        out.append(("HYD", f["id"], f["rule"], name, f.get("element"), f.get("other"), phys, f["status"]))
    return out


def issues_summary(hvac_c, hyd_c):
    topics = {}
    for i in hvac_c["issues"]:
        k = ("HVAC", i["rule"], i.get("network"))
        topics.setdefault(k, []).append("RESOLVED" if hvac_c["counters"].get("open_findings_rev1") == 0 else "?")
    for i in hyd_c["issues"]:
        k = ("HYD", i["rule"], json.dumps(i.get("level")), json.dumps(i.get("wing")), i.get("subject"))
        topics.setdefault(k, []).append(i["status"])

    def topic_status(sts):
        if "UNRESOLVED" in sts or "?" in sts:
            return "UNRESOLVED"
        return "RESOLVED_PENDING_STRUCTURAL_APPROVAL" if "RESOLVED_PENDING_STRUCTURAL_APPROVAL" in sts else "RESOLVED"

    by = Counter(topic_status(v) for v in topics.values())
    return OrderedDict([
        ("issue_records", {"HVAC": len(hvac_c["issues"]), "HYD": len(hyd_c["issues"]),
                           "total": len(hvac_c["issues"]) + len(hyd_c["issues"])}),
        ("issue_records_by_status_HYD", dict(Counter(i["status"] for i in hyd_c["issues"]))),
        ("unique_issues_after_dedup", len(topics)),
        ("dedup_key", "HVAC: rule + network; HYD: rule + level + wing + subject (re-detections in later "
                      "revisions merged)"),
        ("unique_issues_by_status", dict(by)),
        ("unique_issues_resolved", by["RESOLVED"]),
    ])


def clash_summary(recs, active, by_id, stage_checks):
    phys = [r for r in recs if r[6]]
    pairs = OrderedDict()
    for sysn, fid, rule, name, a, b, _, st in phys:
        key = (sysn, frozenset((str(a), str(b))))
        p = pairs.setdefault(key, {"system": sysn, "rule": rule, "rule_name": name, "a": a, "b": b,
                                   "findings": [], "statuses": set()})
        p["findings"].append(fid)
        p["statuses"].add(st)
    cache, res = {}, Counter()
    still = []
    for p in pairs.values():
        sts = p["statuses"]
        status = ("UNRESOLVED" if "UNRESOLVED" in sts else "RESOLVED_PENDING_STRUCTURAL_APPROVAL"
                  if "RESOLVED_PENDING_STRUCTURAL_APPROVAL" in sts else "RESOLVED" if sts <= {"RESOLVED"} else "OTHER")
        oa, ob = resolve(active, by_id, p["a"]), resolve(active, by_id, p["b"])
        if status in ("RESOLVED", "UNRESOLVED"):
            if oa is None or ob is None:
                check = "element replaced (not active in the final model)"
            else:
                check = "overlap present" if overlap(oa, ob, cache) else "no overlap"
        else:
            check = "not re-tested (penetration through a proposed opening)"
        res[(status, check)] += 1
        if status == "RESOLVED" and check == "overlap present":
            still.append({"a": p["a"], "b": p["b"], "rule": p["rule"], "findings": p["findings"][:3]})
    remarks = Counter((r[0], r[2], r[3]) for r in recs if not r[6])
    resolved_ok = sum(v for (s, c), v in res.items() if s == "RESOLVED" and c != "overlap present")
    open_overlap = sum(v for (s, c), v in res.items() if s == "UNRESOLVED" and c == "overlap present")
    return OrderedDict([
        ("definition", "physical clash = hard mesh intersection: HYD rule H3 with clash HARD, HYD rule H11 "
                       "(support vs support), HVAC clash-rule findings without measured clearance; one count per "
                       "unique element pair"),
        ("documented_findings_total", len(recs)), ("physical_findings", len(phys)),
        ("engineering_remark_findings", len(recs) - len(phys)),
        ("engineering_remarks_by_rule", [{"system": s, "rule": r, "name": n, "findings": c}
                                         for (s, r, n), c in sorted(remarks.items())]),
        ("unique_physical_pairs", len(pairs)),
        ("pairs_by_status_and_final_model_check", [{"status": s, "check": c, "pairs": v} for (s, c), v in
                                                   sorted(res.items())]),
        ("resolved_verified", resolved_ok), ("resolved_but_overlap_in_final_model", still[:20]),
        ("awaiting_structural_approval", sum(v for (s, _c), v in res.items()
                                             if s == "RESOLVED_PENDING_STRUCTURAL_APPROVAL")),
        ("open_unresolved", sum(v for (s, _c), v in res.items() if s == "UNRESOLVED")),
        ("open_unresolved_overlap_confirmed", open_overlap),
        ("stages_04_06_final_checks", stage_checks),
        ("note", "Stages 04-06 kept no pre-correction clash records, so their in-run fixes are not counted. Zero "
                 "remaining clashes is not claimed: open pairs and proposed openings awaiting approval remain."),
    ])


# =============================================================================
# 4. FLOOR AREA
# =============================================================================
def floor_area(dd):
    occ = [lv["code"] for lv in dd["levels"] if lv.get("occupied")]
    per = dd.get("gfa_per_floor_m2")
    tot = dd.get("gfa_total_m2")
    slab = {}
    for code in occ:
        ob = bpy.data.objects.get(f"{code}_SLAB")
        if ob is None:
            continue
        mw = p5.world_matrix(ob)
        top = max((mw @ v.co).z for v in ob.data.vertices)
        sc = abs(mw.to_scale().x * mw.to_scale().y)
        slab[code] = round(sum(p.area * sc for p in ob.data.polygons
                               if p.normal.z > 0.99 and abs((mw @ p.center).z - top) < 1e-3), 2)
    # gross outline = union of the footprint grid rectangles grown by the slab edge offset (coordinate compression)
    off = dd.get("slab_edge_offset", 0.0)
    rects = [(r[0] - off, r[1] + off, r[2] - off, r[3] + off) for r in dd["footprint_grid_rects"].values()]
    xs, ys = sorted({v for r in rects for v in r[:2]}), sorted({v for r in rects for v in r[2:]})
    outline = sum((x1 - x0) * (y1 - y0) for x0, x1 in zip(xs, xs[1:], strict=False)
                  for y0, y1 in zip(ys, ys[1:], strict=False)
                  if any(r[0] <= x0 and x1 <= r[1] and r[2] <= y0 and y1 <= r[3] for r in rects))
    return occ, per, tot, outline * len(occ), outline, slab


# =============================================================================
# 5. MAIN
# =============================================================================
def main():
    t0 = time.time()
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    rep_dir = os.path.abspath(argv[argv.index("--reports") + 1] if "--reports" in argv else os.path.join(HERE,
                                                                                                         REPORT_DIR))
    p5.install_hooks()
    src = bpy.data.filepath
    if bpy.context.scene.get("HBC_Stage") != 7:
        raise RuntimeError("Stage 07 model expected (scene HBC_Stage = 7).")
    D = {k: text_json(v) for k, v in TXT.items()}
    repo = {}
    for k, rel in REPO_COPY.items():
        p = os.path.join(HERE, rel)
        if os.path.isfile(p):
            with open(p, encoding="utf-8") as fh:
                rj = json.load(fh)
            diff = sorted(x for x in set(rj) | set(D[k]) if rj.get(x) != D[k].get(x))
            repo[rel] = True if not diff else {"identical": False, "differing_top_level_keys": diff}
    S, ids, active, arch = scan()
    by_id = {}
    for ob in active.values():
        i = ob.get("BIM_ID") or ob.get("HYD_id") or ob.get("HVAC_id")
        if i:
            by_id[i] = ob
    print(f"Stage 08: scan {sum(s['objects'] for s in S.values())} MEP objects ({time.time() - t0:.1f} s)")

    hq, yq, pq, fq, eq, dd = D["hvac_q"], D["hyd_q"], D["plb_q"], D["fp_q"], D["el_q"], D["design"]
    # ---- lengths: record value vs one-pass model value -------------------------------------------
    hv = S["MEP_HVAC"]["len_cat_sys"]
    duct_model = sum(v for (c, _s), v in hv.items() if c == "Duct")
    hyd_sys = {s: v for (c, s), v in S["MEP_HYDRONIC"]["len_cat_sys"].items() if c == "Pipe"}
    hyd_model = sum(hyd_sys.values())
    plb_model = sum(v for (c, _s), v in S["MEP_PLUMBING"]["len_cat_sys"].items() if c == "Pipe")
    fp_model = sum(v for (c, _s), v in S["MEP_FIRE"]["len_cat_sys"].items() if c in ("Pipe", "Pipe Assembly"))
    fp_other = sum(v for (c, _s), v in S["MEP_FIRE"]["len_cat_sys"].items() if c not in ("Pipe", "Pipe Assembly"))
    elt = S["MEP_ELECTRICAL"]["len_type"]
    duct_rec = hq["duct_length_m"]["total_straight_duct"]
    hyd_rec = yq["summary"]["pipe_length_m"]
    plb_rec = sum(pq["pipe_length_m_by_system"].values())
    fp_rec = sum(fq["pipe_length_m_by_system_dn"].values())
    tray_t, lad_t = "Cable Tray Run (Perforated 300x100)", ("Vertical Cable Ladder 400 (ICT riser)",
                                                            "Vertical Cable Ladder 500 (ELEC riser)")
    bus_t = ("Rising Busbar Trunking 1600 A", "Busbar Trunking Run 1600 A (MSB to ELEC riser)")
    tray_rec, tray_model = eq["length_m_by_type"][tray_t], elt[tray_t]
    lad_rec, lad_model = sum(eq["length_m_by_type"][t] for t in lad_t), sum(elt[t] for t in lad_t)
    bus_rec, bus_model = sum(eq["length_m_by_type"][t] for t in bus_t), sum(elt[t] for t in bus_t)
    pipe_rec, pipe_model = hyd_rec + plb_rec + fp_rec, hyd_model + plb_model + fp_model
    net_rec = pipe_rec + duct_rec + tray_rec + lad_rec + bus_rec
    net_model = pipe_model + duct_model + tray_model + lad_model + bus_model
    sys_tol = 5 * LEN_TOL
    L = [
        metric("pipe_hydronic", "Heating and chilled water pipework", hyd_rec, "m", f"{TXT['hyd_q']} summary "
               "(REV8)", hyd_model, LEN_TOL * 4, display=km(hyd_rec), display_unit="km", display_fn=km,
               note=f"heating {yq['summary']['heating_pipe_length_m']} m, chilled water "
                    f"{yq['summary']['chilled_water_pipe_length_m']} m; model value from HYD_Path polylines; "
                    "difference record - model by system: " + json.dumps(
                        {k: round(v - hyd_sys.get(k, 0.0), 2) for k, v in yq["pipe_length_m"]["by_system"].items()
                         if abs(v - hyd_sys.get(k, 0.0)) > 0.005})),
        metric("pipe_plumbing", "Plumbing and drainage pipework", plb_rec, "m", f"{TXT['plb_q']} "
               "pipe_length_m_by_system", plb_model, LEN_TOL, note="by system: " + ", ".join(
                   f"{k} {v}" for k, v in pq["pipe_length_m_by_system"].items())),
        metric("pipe_fire", "Fire protection pipework", fp_rec, "m", f"{TXT['fp_q']} pipe_length_m_by_system_dn",
               fp_model, LEN_TOL, note="sprinkler pipework incl. branch-line assemblies (each counted once) + "
                                       "pump-room pipework; fittings not measured"),
        metric("pipe_total", "Total pipework", pipe_rec, "m", "sum of the three pipework records", pipe_model,
               sys_tol, display=km(pipe_rec), display_unit="km", display_fn=km),
        metric("duct_hvac", "HVAC ductwork (straight)", duct_rec, "m", f"{TXT['hvac_q']} duct_length_m "
               "total_straight_duct (Stage 2.1 REV1)", duct_model, LEN_TOL * 4, display=km(duct_rec),
               display_unit="km", note="supply " + str(hq["duct_length_m"]["by_system"].get("Supply Air")) +
                                       " m, return " + str(hq["duct_length_m"]["by_system"].get("Return Air")) +
                                       " m; fittings centreline excluded"),
        metric("cable_tray", "Cable tray (perforated 300x100)", tray_rec, "m", f"{TXT['el_q']} length_m_by_type",
               tray_model, LEN_TOL, note="horizontal tray runs, centreline incl. 30 hop rises; runs stop at the "
                                         "faces of the 18 tees (tees not measured); vertical ladders and busbar "
                                         "listed separately"),
        metric("cable_ladder", "Vertical cable ladders (risers)", lad_rec, "m", f"{TXT['el_q']} length_m_by_type",
               lad_model, LEN_TOL),
        metric("busbar", "Busbar trunking", bus_rec, "m", f"{TXT['el_q']} length_m_by_type", bus_model, LEN_TOL),
        metric("network_total", "Combined MEP network", net_rec, "m", "pipework + straight ductwork + cable trays, "
               "ladders and busbar", net_model, sys_tol * 2, display=km(net_rec), display_unit="km", display_fn=km,
               note="straight-run centrelines; fittings counted as items, not lengths"),
    ]
    if fp_other:
        L[2]["note"] += f"; {round(fp_other, 2)} m on other FP categories not added"

    # ---- counts --------------------------------------------------------------------------------------
    fc, ec = S["MEP_FIRE"]["cat"], S["MEP_ELECTRICAL"]["cat"]
    hc, yc, pc = S["MEP_HVAC"]["type"], S["MEP_HYDRONIC"]["type"], S["MEP_PLUMBING"]["cat"]
    fcu = sum(v for k, v in yc.items() if k.startswith("Mechanical Equipment") and "Fan Coil" in k)
    hyd_plant = sum(v for k, v in yc.items() if k.startswith("Mechanical Equipment")) - fcu
    C = [
        metric("sprinklers", "Sprinkler heads", fq["sprinkler_heads"]["placed"], "pcs", f"{TXT['fp_q']} "
               "sprinkler_heads.placed", fc["Sprinkler"], note=f"{fq['sprinkler_heads']['omitted']} planned grid "
                                                               "positions omitted (obstacles) - not modelled"),
        metric("led_luminaires", "LED luminaires", eq["luminaires"]["placed"], "pcs", f"{TXT['el_q']} "
               "luminaires.placed", ec["Lighting Fixture"], note=f"{eq['luminaires']['omitted']} grid positions "
                                                                 "omitted (obstacles) - not modelled"),
        metric("fan_coil_units", "Fan coil units", yq["summary"]["fan_coil_units"], "pcs", f"{TXT['hyd_q']} summary",
               fcu),
        metric("vav_boxes", "VAV terminal units", hq["element_counts"]["Terminal Unit | VAV Box"], "pcs",
               f"{TXT['hvac_q']} element_counts", hc.get("Terminal Unit | VAV Box", 0)),
        metric("air_terminals", "Air terminals (diffusers and grilles)",
               hq["element_counts"]["Air Terminal | Ceiling Diffuser 4-Way 600x600"]
               + hq["element_counts"]["Air Terminal | Return Air Grille 600x600"], "pcs", f"{TXT['hvac_q']} "
               "element_counts", sum(v for k, v in hc.items() if k.startswith("Air Terminal"))),
        metric("sanitary_fixtures", "Sanitary fixtures", sum(pq["fixtures_total"].values()), "pcs",
               f"{TXT['plb_q']} fixtures_total", pc["Plumbing Fixture"]
               - S["MEP_PLUMBING"]["type"]["Plumbing Fixture | Vanity Counter"],
               note=f"{S['MEP_PLUMBING']['type']['Plumbing Fixture | Vanity Counter']} vanity counters share the "
                    "Plumbing Fixture category and are not counted as fixtures"),
    ]
    E = [
        metric("eq_ahu", "Air handling units", hq["element_counts"]["Mechanical Equipment | Air Handling Unit"],
               "pcs", f"{TXT['hvac_q']} element_counts", hc.get("Mechanical Equipment | Air Handling Unit", 0)),
        metric("eq_hydronic_plant", "Hydronic plant (chillers, boilers, heat exchangers, pumps, vessels)",
               yq["summary"]["plant_equipment"], "pcs", f"{TXT['hyd_q']} summary", hyd_plant),
        metric("eq_fcu", "Fan coil units", yq["summary"]["fan_coil_units"], "pcs", f"{TXT['hyd_q']} summary", fcu),
        metric("eq_vav", "VAV terminal units", hq["element_counts"]["Terminal Unit | VAV Box"], "pcs",
               f"{TXT['hvac_q']} element_counts", hc.get("Terminal Unit | VAV Box", 0)),
        metric("eq_plumbing_plant", "Plumbing plant (tanks, boosters, water heaters)",
               pq["count_by_category"]["Mechanical Equipment"], "pcs", f"{TXT['plb_q']} count_by_category",
               pc["Mechanical Equipment"]),
        metric("eq_fire_pump_set", "Fire pump set (pumps, controllers, tank)", sum(fq["equipment"].values()), "pcs",
               f"{TXT['fp_q']} equipment", fc["Mechanical Equipment"] + fc["Electrical Equipment"]),
        metric("eq_lv_distribution", "LV switchboard, distribution boards, tap-offs", sum(eq["equipment"].values()),
               "pcs", f"{TXT['el_q']} equipment", ec["Electrical Equipment"]),
    ]

    # ---- elements by system ------------------------------------------------------------------------
    rec_elems = {"MEP_HVAC": sum(hq["element_counts"].values()),
                 "MEP_HYDRONIC": yq["summary"]["elements"] - yq["summary"]["reserved_zones"],
                 "MEP_PLUMBING": pq["objects_total"] - sum(v for k, v in pq["count_by_category"].items()
                                                           if k.startswith("Builder") or k in NON_ENGINEERING
                                                           or k == "Coordination Zone"),
                 "MEP_FIRE": fq["objects_total"] - sum(v for k, v in fq["count_by_category"].items()
                                                       if k.startswith("Builder")),
                 "MEP_ELECTRICAL": eq["objects_total"] - sum(v for k, v in eq["count_by_category"].items()
                                                             if k.startswith("Builder"))}
    els = [metric(f"elements_{g[4:].lower()}", f"{lab} elements", rec_elems[g], "pcs", "stage record minus "
                  "builder's work, reserved zones and non-engineering context", S[g]["elements"],
                  note=f"Blender objects {S[g]['objects']}, shared meshes {S[g]['meshes']}")
           for g, lab in SYSTEMS.items()]
    tot_rec, tot_model = sum(rec_elems.values()), sum(S[g]["elements"] for g in SYSTEMS)
    dup = {k: v for k, v in ids.items() if v > 1}
    els.append(metric("elements_total", "MEP engineering elements", tot_rec, "pcs", "sum of the system records",
                      tot_model, uncertain="duplicate element IDs in the model" if dup else None,
                      note="one element = one active engineering record with a unique ID; each Blender object "
                           "carries one record, mesh data is shared; HVAC is checked against its element_counts "
                           "and the model scan (no HVAC element file in the repository)"))
    els[-1]["unique_ids_in_model"], els[-1]["duplicate_ids_in_model"] = len(ids), len(dup)
    els[-1]["record_files_check"] = record_check(yq["summary"].get("elements_superseded_stage3_3", 0),
                                                 {g: S[g]["elements"] for g in SYSTEMS})

    # ---- building --------------------------------------------------------------------------------------
    occ, per, gfa, gross, outline, slab = floor_area(dd)
    net = round(sum(slab.values()), 2)
    B = [metric("floors", "Floors (above ground, occupied)", len(occ), "floors", f"{TXT['design']} levels",
                len([c for c in occ if bpy.data.objects.get(f"{c}_SLAB")])),
         metric("gfa", "Gross floor area", gfa, "m2", f"{TXT['design']} gfa_total_m2", gross, 0.5,
                display_unit="m²", note=f"gross slab outline: {round(outline, 2)} m2 per floor (footprint grid "
                                        f"rectangles + {dd.get('slab_edge_offset')} m slab edge) x {len(occ)} "
                                        "floors; shafts, cores and stairs not deducted"),
         OrderedDict([("key", "floor_slab_area_net"), ("label", "Net floor slab area (cores, shafts, stairs "
                                                                 "deducted)"), ("raw_value", net), ("unit", "m2"),
                      ("display_value", thousands(net)), ("display_unit", "m²"),
                      ("source", "measured from the top faces of the L01-L06 slab meshes"),
                      ("model_value", net), ("status", "MEASURED_FROM_MODEL"), ("publish", True),
                      ("publish_raw_value", True), ("note", f"per floor {slab}")])]

    # ---- issues and clashes ------------------------------------------------------------------------------
    stage_checks = {s: {"hard_clashes_existing": q["clash_check"]["hard_clashes_existing"],
                        "hard_clashes_internal": q["clash_check"]["hard_clashes_internal"],
                        "penetrations_in_proposed_openings": q["clash_check"]["penetrations_in_proposed_openings"],
                        "proposed_openings": sum(v for k, v in q["count_by_category"].items()
                                                 if k.startswith("Builder"))}
                    for s, q in (("stage_04", pq), ("stage_05", fq), ("stage_06", eq))}
    openings = {"stage_03_3": yq["summary"]["proposed_openings"]}
    openings.update({s: v["proposed_openings"] for s, v in stage_checks.items()})
    recs = clash_records(D["hvac_c"], D["hyd_c"])
    ISS = issues_summary(D["hvac_c"], D["hyd_c"])
    CL = clash_summary(recs, active, by_id, stage_checks)
    CL["stages_04_06_note"] = ("penetrations = passes of new pipework or trays through proposed openings, counted per "
                               "pass; they are neither clashes nor openings")
    print(f"Stage 08: issues {ISS['unique_issues_after_dedup']}, physical pairs {CL['unique_physical_pairs']}, "
          f"resolved verified {CL['resolved_verified']}, open {CL['open_unresolved']} ({time.time() - t0:.1f} s)")
    K = [
        metric("issues_unique", "Coordination issues documented (unique)", ISS["unique_issues_after_dedup"], "pcs",
               f"{TXT['hvac_c']} + {TXT['hyd_c']} issues (deduplicated)"),
        metric("issues_resolved", "Coordination issues resolved (unique)", ISS["unique_issues_resolved"], "pcs",
               "same, status RESOLVED for every record of the issue"),
        metric("clashes_detected", "Physical clashes detected (unique pairs)", CL["unique_physical_pairs"], "pcs",
               "HVAC + HYD clash findings, one per element pair"),
        metric("clashes_resolved", "Physical clashes resolved", CL["resolved_verified"], "pcs",
               "resolved pairs re-tested on the final meshes: no overlap or element replaced",
               CL["resolved_verified"] + len(CL["resolved_but_overlap_in_final_model"])),
        metric("clash_pairs_pending_approval", "Clash pairs pending structural approval of proposed openings",
               CL["awaiting_structural_approval"], "pairs", "HYD H3 HARD pairs resolved by routing through proposed "
               "openings (element pairs, not openings)", display_unit="pairs"),
        metric("clashes_open", "Open physical clashes (support pairs)", CL["open_unresolved"], "pcs",
               "HYD H11 unresolved pairs", CL["open_unresolved_overlap_confirmed"]),
        metric("proposed_openings_awaiting_approval", "Proposed openings awaiting structural approval",
               sum(openings.values()), "pcs", "Stage 3.3 summary proposed_openings + Stage 04/05/06 builder's-work "
               "records", uncertain="sum of per-stage records; openings shared between stages not checked",
               note=" + ".join(f"{k} {v}" for k, v in openings.items())),
    ]
    for m in K[:3] + K[4:5]:
        m["status"], m["publish"], m["publish_raw_value"] = "DOCUMENTED", True, True
    K[5]["publish"] = False
    K[5]["note"] = "shown only as an open item, never as a headline"
    K[6]["status"] = "DOCUMENTED"

    disc = [{"metric": m["key"], "record": m["raw_value"], "model": m["model_value"], "status": m["status"]}
            for m in L + C + E + els + B if m["status"] in ("DISCREPANCY", "VERIFIED_AT_DISPLAY_PRECISION")]
    hyd_sum_parts = sum(yq["summary"][k] for k in ("pipes", "fittings", "valves_and_accessories", "fan_coil_units",
                                                   "plant_equipment", "supports", "support_packer_sets"))
    if hyd_sum_parts != yq["summary"]["elements"] - yq["summary"]["reserved_zones"]:
        dbl = {t: sum(v.values()) for t, v in yq.get("valves_and_accessories", {}).items()
               if isinstance(v, dict) and f"Mechanical Equipment | {t}" in yc}
        disc.append({"metric": "hydronic summary categories", "record": hyd_sum_parts,
                     "model": S["MEP_HYDRONIC"]["elements"], "status": "EXPLAINED",
                     "double_counted_in_summary": dbl,
                     "note": f"Stage 3.3 summary subtotals add up to {hyd_sum_parts}, {hyd_sum_parts - S['MEP_HYDRONIC']['elements']} "
                             "more than its own element total (= model): the types listed are Mechanical Equipment "
                             "records counted both in plant_equipment and in the valves_and_accessories table; no "
                             "element is missing. Model category counts: " + json.dumps(dict(S["MEP_HYDRONIC"]["cat"]))})
    if dup:
        disc.append({"metric": "duplicate element IDs", "record": len(dup), "model": list(dup)[:10]})

    pub = {m["key"]: m for m in L + C + E + els + B + K}
    overlay_keys = [("network_total", "MEP NETWORKS"), ("elements_total", "MEP ELEMENTS"),
                    ("sprinklers", "SPRINKLER HEADS"), ("led_luminaires", "LED LUMINAIRES"),
                    ("clashes_resolved", "CLASHES RESOLVED"), ("gfa", "FLOOR AREA"), ("floors", "FLOORS")]
    overlay = [{"key": k, "label": lab, "value": pub[k]["display_value"], "unit": pub[k]["display_unit"],
                "raw_value": pub[k]["raw_value"], "status": pub[k]["status"]}
               for k, lab in overlay_keys if pub[k]["publish"]]
    lv_counts = {g: dict(sorted(S[g]["levels"].items())) for g in SYSTEMS}
    J = OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", "08 Verified statistics for animation"),
        ("revision", REVISION),
        ("disclaimer", DISCLAIMER), ("generated", time.strftime("%Y-%m-%d %H:%M:%S")),
        ("source_model", {"file": os.path.basename(src), "md5": p4.file_md5(src) if os.path.isfile(src) else None,
                          "opened_read_only": True, "saved": False}),
        ("sources_embedded_text_blocks", list(TXT.values())), ("repo_copies_identical", repo),
        ("definitions", OrderedDict([
            ("active", "objects with a Stage 07 visibility group other than HELPERS: superseded REV objects, issue "
                       "markers, builder's-work proposals and cutters, reserved zones, cameras and route curves are "
                       "excluded; visibility presets do not matter"),
            ("blender_objects", "datablocks in the model"), ("shared_meshes", "unique mesh datablocks behind them"),
            ("engineering_elements", "active MEP objects with their own element ID, excluding non-engineering "
                                     "context (Stage 04 IPS boxing panels)"),
            ("lengths", "straight-run centrelines from element records; fittings counted as items"),
            ("status", "VERIFIED = record equals the one-pass model value; DOCUMENTED = taken from the "
                       "coordination records; SOURCE_ONLY / DISCREPANCY are not published")])),
        ("building", B), ("network_lengths", L), ("counts", C), ("equipment_by_category", E),
        ("elements_by_system", els), ("elements_by_level", lv_counts),
        ("architecture_objects_active", dict(arch)),
        ("issues", ISS), ("physical_clashes", CL), ("clash_counters", K),
        ("discrepancies", disc),
        ("animation", OrderedDict([
            ("element_counters", [{"key": m["key"], "label": m["label"].replace(" elements", ""),
                                   "value": m["raw_value"], "display": m["display_value"]} for m in els
                                  if m["publish"]]),
            ("network_counters", [{"key": m["key"], "label": m["label"], "value": m["raw_value"],
                                   "display": m["display_value"], "unit": m["display_unit"]} for m in L
                                  if m["publish"]]),
            ("clash_counters", [{"key": m["key"], "label": m["label"], "value": m["raw_value"]} for m in K
                                if m["publish"]]),
            ("open_items_line", f"Open: {CL['open_unresolved']} support-pair intersections; "
                                f"{CL['awaiting_structural_approval']} clash pairs await structural approval of "
                                "proposed openings"),
            ("final_overlay", overlay)])),
        ("carried_open_items", {"stage_03_3": {"hydraulic_trapeze_support_pairs_intersecting": 24,
                                               "structural_openings_awaiting_approval": 28,
                                               "anchor_details_awaiting_confirmation": 96},
                                "stage_04": 18, "stage_05": 2, "stage_06": 19}),
    ])
    os.makedirs(rep_dir, exist_ok=True)
    with open(os.path.join(rep_dir, OUT), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(json.dumps(J, indent=1, ensure_ascii=False))
    for m in L + C + E + els + B + K:
        print(f"  {m['status']:<12} {m['key']:<26} {m['raw_value']} / model {m['model_value']} publish {m['publish']}")
    print("  DISCREPANCIES", json.dumps(disc)[:1500])
    print(f"Stage 08: written {os.path.join(rep_dir, OUT)} ({time.time() - t0:.1f} s); model not saved")


if __name__ == "__main__":
    main()
