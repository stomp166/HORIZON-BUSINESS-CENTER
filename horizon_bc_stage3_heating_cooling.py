"""
HORIZON BUSINESS CENTER - STAGE 3 - HEATING AND COOLING (HYDRONIC) ENGINEERING SYSTEMS
======================================================================================
AI-assisted engineering demonstration model - NOT a construction design.

Continues the validated Stage 2.1 model (HORIZON_BC_STAGE_02_1.blend). Stage 1
architecture/structure, Stage 2 ventilation, Stage 2.1 corrections, element IDs,
text blocks and revision history are never edited: everything in this stage is
tagged HBC_Stage = 3, lives under the HYDRONIC_SYSTEMS collection tree, uses HYD_*
materials and "HBC_S3_BWO" Boolean modifiers (proposed builder's work, reversible).

Run (Blender 5.3.1):
    blender -b HORIZON_BC_STAGE_02_1.blend -P horizon_bc_stage3_heating_cooling.py
    blender -b -P horizon_bc_stage3_heating_cooling.py -- --in <stage 2.1 blend>
            [--out HORIZON_BC_STAGE_03.blend] [--reports <dir>] [--no-render]
            [--samples N] [--res 1920x1080] [--views building,floor_L03,...]
or open the Stage 2.1 (or Stage 3) file in the UI and run the script from the
Text Editor (no file is written then unless --out is given; no renders in the UI).
Preview renders only (no rebuild, the .blend is not modified) - for a GPU workstation:
    blender -b HORIZON_BC_STAGE_03.blend -P horizon_bc_stage3_heating_cooling.py -- --render-only
            [--samples N] [--res WxH] [--views building,building_iso,roof_plant,floor_L03,
             interior_L03,riser_L03,plan_L03] [--reports <dir>]
Renders use the scene's render engine and settings (EEVEE, 1920x1080, Stage 1 set-up)
and the cameras in HYD_99_VIEWS; output HBC_Stage3_Reports/renders/HBC_S3_*.png.
Re-running on a Stage 3 file rolls the previous Stage 3 run back first and
rebuilds it identically (safe repeated execution).

Concept
-------
* Four-pipe system: chilled water (CHW 7/13 C) and low-temperature hot water
  (LTHW 60/40 C), variable flow, 2-port pressure-independent control valves.
* One rooftop plant per wing (west wing roof / east wing roof):
  air-cooled glycol chiller -> plate heat exchanger -> CHW; condensing boiler
  cascade -> plate heat exchanger -> LTHW; twin-head inline pumps (primary and
  secondary), expansion vessels, air & dirt separators, flow/return headers.
* Each header pair feeds three circuits: the south and north wing-tip MEP risers
  (MS-S / MS-N, perimeter fan coil units) and the AHU coil connections.
* Perimeter 4-pipe concealed ceiling fan coil units, one per facade bay
  (18 per wing and floor, 216 in total) hung in the beam bays above the
  pipework; pipework runs below the beams in the perimeter service strips that
  are free of ductwork; risers in the free south strip of each MS riser.
* Workflow: REV0 = first-pass layout (2D routing at nominal service tiers,
  first-pass sizing on a 400 Pa/m pressure gradient) -> validation round 1 ->
  automatic corrections -> REV1 -> validation round 2 -> ... until no finding
  can be corrected automatically. Remaining findings are reported as UNRESOLVED,
  never filtered out. Superseded REV0 objects are kept hidden in
  HYD_80_SUPERSEDED_REV0 and excluded from clash detection (like the Stage 2.1
  REV0 HVAC objects).
"""

import bpy
import math
import json
import os
import sys
import time
import hashlib
from collections import defaultdict, OrderedDict
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree

# =============================================================================
# 0. CONFIGURATION
# =============================================================================
STAGE = 3
TAG = "HBC_Stage3"
ROOT = "HYDRONIC_SYSTEMS"
STAGE1_ROOT = "HORIZON_BUSINESS_CENTER"
HVAC_ROOT = "HVAC_SYSTEMS"
BWO_PREFIX = "HBC_S3_BWO"
DEFAULT_IN = "HORIZON_BC_STAGE_02_1.blend"
DEFAULT_OUT = "HORIZON_BC_STAGE_03.blend"
REPORT_DIR = "HBC_Stage3_Reports"
TXT = {
    "elements": "HBC_HeatingCooling_Elements.json",
    "elements_rev0": "HBC_HeatingCooling_Elements_REV0.json",
    "quantities": "HBC_HeatingCooling_Quantities.json",
    "quantities_rev0": "HBC_HeatingCooling_Quantities_REV0.json",
    "report": "HBC_HeatingCooling_ValidationReport.txt",
    "corrections": "HBC_HeatingCooling_Corrections.json",
}
HVAC_EXCLUDE = ("HVAC_80_", "HVAC_90_", "HVAC_91_", "HVAC_92_", "HVAC_93_", "HVAC_99_")

CLEARANCE = 0.025          # insulation outer surface to anything (soft clash)
CONTACT_GAP = 0.002        # connectivity: element must touch its parent
MAX_ROUNDS = 8                     # validation rounds (stops earlier when no correction is left)
SEG_BIG, SEG_SMALL = 16, 12

WEST_X, EAST_X = 0.0, 58.8          # building extents (mirror x' = 58.8 - x)
NORTH_Y = 67.2                      # mirror y' = 67.2 - y

# =============================================================================
# 1. PIPE DATA, FLUIDS, HYDRAULICS
# =============================================================================
# Steel pipe EN 10255 (medium) <= DN50, EN 10220/10216 >= DN65: DN -> (OD mm, wall mm)
PIPE = OrderedDict([
    (15, (21.3, 2.6)), (20, (26.9, 2.6)), (25, (33.7, 3.2)), (32, (42.4, 3.2)),
    (40, (48.3, 3.2)), (50, (60.3, 3.6)), (65, (76.1, 3.6)), (80, (88.9, 4.0)),
    (100, (114.3, 4.5)), (125, (139.7, 5.0)), (150, (168.3, 5.6)), (200, (219.1, 6.3)),
])
DNS = list(PIPE)
ROUGHNESS = 0.046e-3        # commercial steel, m

# fluid properties at mean temperature: rho kg/m3, nu m2/s, cp kJ/kgK
FLUID = {
    "CHW": {"name": "water 10 C (CHW 7/13 C)", "rho": 999.7, "nu": 1.31e-6, "cp": 4.19, "dT": 6.0},
    "LTHW": {"name": "water 50 C (LTHW 60/40 C)", "rho": 988.0, "nu": 0.556e-6, "cp": 4.18, "dT": 20.0},
    "CHG": {"name": "propylene glycol 30 % at 9 C (primary 6/12 C)", "rho": 1030.0, "nu": 3.4e-6,
            "cp": 3.85, "dT": 6.0},
    "PHW": {"name": "water 65 C (boiler primary 75/55 C)", "rho": 980.0, "nu": 0.43e-6, "cp": 4.19, "dT": 20.0},
}
GRADIENT_LIMIT = 400.0      # Pa/m  (first-pass sizing basis and validation rule H2)


def v_limit(dn):
    """Validation rule H1 (project criteria after CIBSE Guide C / BSRIA practice)."""
    return 1.0 if dn <= 50 else (1.5 if dn <= 150 else 2.0)


def pipe_id(dn):
    od, t = PIPE[dn]
    return (od - 2 * t) / 1000.0


def pipe_od(dn):
    return PIPE[dn][0] / 1000.0


def hydraulics(q_ls, dn, fluid):
    """Velocity m/s and pressure gradient Pa/m (Darcy-Weisbach, Swamee-Jain)."""
    if q_ls <= 0:
        return 0.0, 0.0
    f = FLUID[fluid]
    d = pipe_id(dn)
    v = q_ls / 1000.0 / (math.pi * d * d / 4)
    re = v * d / f["nu"]
    if re < 2300:
        lam = 64.0 / re
    else:
        lam = 0.25 / math.log10(ROUGHNESS / (3.7 * d) + 5.74 / re ** 0.9) ** 2
    return v, lam / d * f["rho"] * v * v / 2


def size_pipe(q_ls, fluid, rule):
    """rule 'rev0': smallest DN with R <= 400 Pa/m (first-pass sizing).
    rule 'full': smallest DN that also meets the velocity limit (rule H1)."""
    for dn in DNS:
        if dn < 15:
            continue
        v, r = hydraulics(q_ls, dn, fluid)
        if r <= GRADIENT_LIMIT and (rule == "rev0" or v <= v_limit(dn)):
            return dn
    return DNS[-1]


def flow_ls(kw, fluid):
    f = FLUID[fluid]
    return kw / (f["rho"] / 1000.0 * f["cp"] * f["dT"])


def insul_mm(fam, dn, outdoor):
    """Insulation thickness (mm). CHW/glycol: condensation control (BS 5422 style);
    LTHW: heat-loss control. Outdoor (roof/plant): +10 mm under aluminium cladding."""
    if fam in ("CHW", "CHG"):
        t = 25 if dn <= 50 else (32 if dn <= 100 else 40)
    else:
        t = 25 if dn <= 40 else (30 if dn <= 100 else 40)
    return t + (10 if outdoor else 0)


def r_out(fam, dn, outdoor):
    return pipe_od(dn) / 2 + insul_mm(fam, dn, outdoor) / 1000.0


def elbow_r(fam, dn, outdoor):
    """Centre-line bend radius: long radius 1.5 DN, never tighter than the
    insulated pipe allows (pre-formed insulated bends)."""
    return max(1.5 * dn / 1000.0, r_out(fam, dn, outdoor) + 0.012)


# max support spacing for horizontal insulated steel pipe (m) by DN
SUPPORT_SPACING = [(20, 1.8), (32, 2.4), (50, 2.7), (80, 3.0), (100, 3.6), (150, 4.2), (200, 4.8)]


def support_spacing(dn):
    for d, s in SUPPORT_SPACING:
        if dn <= d:
            return s
    return 4.8


SYSTEMS = {
    # code: (name, family, role, cad layer, plan symbol colour key)
    "HWF": ("LTHW Heating Flow", "LTHW", "F", "M-HYD-HTG-FLOW"),
    "HWR": ("LTHW Heating Return", "LTHW", "R", "M-HYD-HTG-RETN"),
    "CHWF": ("Chilled Water Flow", "CHW", "F", "M-HYD-CHW-FLOW"),
    "CHWR": ("Chilled Water Return", "CHW", "R", "M-HYD-CHW-RETN"),
    "CHGF": ("Glycol Primary Flow", "CHG", "F", "M-HYD-CHG-FLOW"),
    "CHGR": ("Glycol Primary Return", "CHG", "R", "M-HYD-CHG-RETN"),
    "PHWF": ("Primary Heating Flow", "PHW", "F", "M-HYD-PHW-FLOW"),
    "PHWR": ("Primary Heating Return", "PHW", "R", "M-HYD-PHW-RETN"),
    "HEQ": ("Hydronic Equipment", "-", "-", "M-HYD-EQPM"),
    "HSUP": ("Hydronic Supports", "-", "-", "M-HYD-HNGR"),
    "RSV": ("Reserved Coordination Zone", "-", "-", "M-RSV-ZONE"),
}


def fam_of(sys_code):
    return SYSTEMS[sys_code][1]


def is_heating(sys_code):
    return fam_of(sys_code) in ("LTHW", "PHW")


def fmt_dn(dn):
    return f"DN{dn}"


# =============================================================================
# 2. SITE DATA (read from the Stage 1 design data text block)
# =============================================================================
class Site:
    def __init__(self):
        dd = json.loads(bpy.data.texts["HBC_DesignData.json"].as_string())
        self.dd = dd
        self.levels = dd["levels"]
        self.occ = [i for i, l in enumerate(self.levels) if l["occupied"]]
        self.roof = dd["roof"]["elevation"]
        self.parapet_top = dd["roof"]["parapet_top"]
        st = dd["structure"]
        self.slab_t, self.beam_d = st["slab_t"], st["beam"][1]
        self.cols = st["columns_by_level"]
        self.bay = dd["grid"]["bay"]
        self.shafts = {s["id"]: s for s in dd["shafts"]}
        self.wing_cores = dd["wing_cores"]

    def code(self, i):
        return self.levels[i]["code"]

    def lv(self, i):
        z = self.levels[i]["elevation"]
        zn = self.levels[i + 1]["elevation"]
        bs = zn - self.beam_d             # beam soffit
        ss = zn - self.slab_t             # slab soffit
        return {"code": self.code(i), "z": z, "zn": zn, "bs": bs, "ss": ss, "ceil": bs - 0.40,
                "zA": bs - 0.29,             # service tier A (lower)
                "zB": bs - 0.12,             # service tier B (upper, below the beams)
                "zH": bs + 0.075,            # hop tier (above ductwork, inside a beam bay)
                "zf0": bs + 0.06,            # fan coil unit underside
                "zstub": bs + 0.16,          # fan coil coil connections
                "col": self.cols[self.code(i)] / 2}


def mirror_fn(quad):
    mx, my = quad[1] == "E", quad[0] == "N"

    def P(x, y, z=0.0):
        return Vector((EAST_X - x if mx else x, NORTH_Y - y if my else y, z))

    def D(dx, dy, dz=0.0):
        return Vector((-dx if mx else dx, -dy if my else dy, dz))
    return P, D


# =============================================================================
# 3. GEOMETRY KERNEL
# =============================================================================
BOX_FACES = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))


def perp(u):
    a = Vector((0, 0, 1)) if abs(u.z) < 0.9 else Vector((1, 0, 0))
    p = u.cross(a).normalized()
    return p, u.cross(p).normalized()


class Geo:
    """Mesh accumulator in world coordinates. infl > 0 builds the clearance
    envelope (outer surfaces grown by infl) used for soft-clash testing."""
    __slots__ = ("v", "f", "m", "s", "infl", "env", "cut")

    def __init__(self, infl=0.0, cut=0.0):
        self.v, self.f, self.m, self.s, self.infl = [], [], [], [], infl
        self.env = infl > 0
        self.cut = cut                      # clash bodies: contact ends (rod tops, feet) pulled back

    def add(self, verts, faces, mat, ns=0):
        """ns = number of leading faces shaded smooth (curved surfaces)."""
        o = len(self.v)
        self.v.extend(verts)
        for j, fc in enumerate(faces):
            self.f.append(tuple(o + i for i in fc))
            self.m.append(mat)
            self.s.append(j < ns)

    def box(self, x0, x1, y0, y1, z0, z1, mat=0):
        d = self.infl
        x0, x1 = min(x0, x1) - d, max(x0, x1) + d
        y0, y1 = min(y0, y1) - d, max(y0, y1) + d
        z0, z1 = min(z0, z1) - d, max(z0, z1) + d
        self.add([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                  (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], BOX_FACES, mat)

    def obox(self, c, ax, ay, hx, hy, hz, mat=0):
        """Oriented box: centre c, unit axes ax, ay (az = ax x ay), half sizes."""
        d = self.infl
        hx, hy, hz = hx + d, hy + d, hz + d
        az = ax.cross(ay)
        vs = []
        for sz in (-1, 1):
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                vs.append(tuple(c + ax * (sx * hx) + ay * (sy * hy) + az * (sz * hz)))
        self.add(vs, BOX_FACES, mat)

    def cyl(self, a, b, r, seg=None, mat=0, cap=True):
        a, b = Vector(a), Vector(b)
        d = b - a
        L = d.length
        if L < 1e-6:
            return
        u = d / L
        a, b, r = a - u * self.infl, b + u * self.infl, r + self.infl
        seg = seg or (SEG_BIG if r > 0.06 else SEG_SMALL)
        p, q = perp(u)
        ring = [p * math.cos(2 * math.pi * k / seg) + q * math.sin(2 * math.pi * k / seg) for k in range(seg)]
        vs = [tuple(a + w * r) for w in ring] + [tuple(b + w * r) for w in ring]
        fs = [(k, (k + 1) % seg, seg + (k + 1) % seg, seg + k) for k in range(seg)]
        if cap:
            fs.append(tuple(range(seg - 1, -1, -1)))
            fs.append(tuple(range(seg, 2 * seg)))
        self.add(vs, fs, mat, seg)

    def cone(self, a, b, r0, r1, seg=None, mat=0):
        a, b = Vector(a), Vector(b)
        d = b - a
        L = d.length
        if L < 1e-6:
            return
        u = d / L
        a, b = a - u * self.infl, b + u * self.infl
        r0, r1 = r0 + self.infl, r1 + self.infl
        seg = seg or (SEG_BIG if max(r0, r1) > 0.06 else SEG_SMALL)
        p, q = perp(u)
        ring = [p * math.cos(2 * math.pi * k / seg) + q * math.sin(2 * math.pi * k / seg) for k in range(seg)]
        vs = [tuple(a + w * r0) for w in ring] + [tuple(b + w * r1) for w in ring]
        fs = [(k, (k + 1) % seg, seg + (k + 1) % seg, seg + k) for k in range(seg)]
        fs.append(tuple(range(seg - 1, -1, -1)))
        fs.append(tuple(range(seg, 2 * seg)))
        self.add(vs, fs, mat, seg)

    def bend(self, c, e1, e2, R, r, nb=6, seg=None, mat=0):
        """Quarter torus (90 deg bend) around centre c, from c + R e1 to c + R e2."""
        r = r + self.infl
        seg = seg or (SEG_BIG if r > 0.06 else SEG_SMALL)
        e3 = e1.cross(e2)
        rings = []
        for j in range(nb + 1):
            t = (math.pi / 2) * j / nb
            N = e1 * math.cos(t) + e2 * math.sin(t)
            P = c + N * R
            rings.append([tuple(P + (e3 * math.cos(2 * math.pi * k / seg) + N * math.sin(2 * math.pi * k / seg)) * r)
                          for k in range(seg)])
        vs = [p for rg in rings for p in rg]
        fs = []
        for j in range(nb):
            o0, o1 = j * seg, (j + 1) * seg
            for k in range(seg):
                fs.append((o0 + k, o0 + (k + 1) % seg, o1 + (k + 1) % seg, o1 + k))
        if self.env:                                   # closed envelope
            fs.append(tuple(range(seg - 1, -1, -1)))
            fs.append(tuple(range(nb * seg, (nb + 1) * seg)))
        self.add(vs, fs, mat, nb * seg)

    def disc(self, c, u, r, t, mat=0, seg=None):
        u = Vector(u).normalized()
        self.cyl(Vector(c) - u * t / 2, Vector(c) + u * t / 2, r, seg, mat)

    def bbox(self):
        if not self.v:
            return None
        xs, ys, zs = zip(*self.v)
        return [min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)]


def aabb_gap(a, b):
    return max(0.0, a[0] - b[3], b[0] - a[3], a[1] - b[4], b[1] - a[4], a[2] - b[5], b[2] - a[5])


def aabb_hit(a, b, m=0.0):
    return all(a[k] - m <= b[k + 3] and b[k] - m <= a[k + 3] for k in range(3))


def rnd(v, n=3):
    return [round(c, n) for c in v]


class GridHash:
    def __init__(self, cell=3.0):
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
# 4. PRELIMINARY LOAD CALCULATIONS (documented assumptions)
# =============================================================================
BASIS = OrderedDict([
    ("climate", "temperate-continental (Central/Eastern European city, Kyiv-type data assumed): "
                "winter -22 C; summer 31 C dry bulb / 22 C wet bulb"),
    ("indoor", {"winter_C": 21.0, "summer_C": 24.0, "summer_rh_pct": 50}),
    ("facade", {"U_vision_W_m2K": 1.3, "U_spandrel_W_m2K": 0.35, "g_value": 0.35,
                "internal_blind_factor": 0.75, "solar_storage_factor": 0.80, "frame_factor": 0.95,
                "spandrel_sol_air_dT_K": 15.0}),
    ("solar_peak_on_facade_W_m2", {"S": 450.0, "E": 600.0, "W": 600.0, "N": 150.0}),
    ("infiltration_ach", {"winter": 0.20, "summer": 0.10}),
    ("perimeter_zone_depth_m", 4.4),
    ("allowances", {"thermal_bridges": 0.10, "heating_pick_up": 0.15, "fcu_latent": 0.10,
                    "pipe_heat_gain_loss": 0.05, "plant_diversity_cooling": 0.90}),
    ("load_split", "perimeter fan coil units take the facade loads (solar, conduction, infiltration) "
                   "in heating and cooling; the Stage 2 VAV air system (AHU coils) takes ventilation, "
                   "dehumidification and internal gains (people 10 m2/p, lighting 8 W/m2, equipment 15 W/m2)"),
    ("ahu", {"outdoor_air_L_s_person": 12.5, "occupancy_m2_person": 10.0, "net_to_gross": 0.85,
             "off_coil_cooling_C": 12.5, "off_coil_rh_pct": 95, "supply_heating_C": 18.0,
             "return_air_C": 24.0, "return_rh_pct": 50, "heat_recovery": "none modelled (see limitations)"}),
    ("temperatures", {"CHW": "7/13 C", "LTHW": "60/40 C", "glycol primary": "6/12 C (30 % PG)",
                      "boiler primary": "75/55 C"}),
    ("terminal_pressure_drops_kPa", {"fan_coil_coil": 20.0, "picv_min": 20.0, "ahu_coil_chw": 40.0,
                                     "ahu_coil_lthw": 25.0, "phe_secondary": 40.0, "strainer": 8.0,
                                     "air_separator": 5.0}),
    ("fittings_allowance", "pipe friction x 1.35 for fittings and valves on the index run "
                           "(preliminary; replaced by component zeta values at detailed design)"),
])


def p_ws(t):                              # saturation pressure, kPa (Magnus)
    return 0.61094 * math.exp(17.625 * t / (t + 243.04))


def hum_ratio_rh(t, rh, p=101.325):
    pw = rh * p_ws(t)
    return 0.622 * pw / (p - pw)


def hum_ratio_wb(t, twb, p=101.325):
    ws = 0.622 * p_ws(twb) / (p - p_ws(twb))
    return ((2501 - 2.326 * twb) * ws - 1.006 * (t - twb)) / (2501 + 1.86 * t - 4.186 * twb)


def enthalpy(t, w):
    return 1.006 * t + w * (2501 + 1.86 * t)


def fcu_load(site, i, orient, width):
    """Facade zone loads for one fan coil unit (one facade bay)."""
    b, fa, al = BASIS["indoor"], BASIS["facade"], BASIS["allowances"]
    z, zn = site.levels[i]["elevation"], site.levels[i + 1]["elevation"]
    glass_h = (zn - 0.85) - (z if i == 0 else z + 0.15)
    a_g = width * glass_h * fa["frame_factor"]
    a_s = width * (zn - z) - a_g
    vol = width * BASIS["perimeter_zone_depth_m"] * (site.lv(i)["ceil"] - z)
    t_out_w, t_out_s = -22.0, 31.0
    dtw, dts = b["winter_C"] - t_out_w, t_out_s - b["summer_C"]
    # heating
    q_cond = (a_g * fa["U_vision_W_m2K"] + a_s * fa["U_spandrel_W_m2K"]) * dtw
    q_inf = BASIS["infiltration_ach"]["winter"] * vol / 3600 * 1.2 * 1006 * dtw
    heat = (q_cond * (1 + al["thermal_bridges"]) + q_inf) * (1 + al["heating_pick_up"]) / 1000
    # cooling
    sol = a_g * BASIS["solar_peak_on_facade_W_m2"][orient] * fa["g_value"] * fa["internal_blind_factor"] \
        * fa["solar_storage_factor"]
    cond = a_g * fa["U_vision_W_m2K"] * dts + a_s * fa["U_spandrel_W_m2K"] * fa["spandrel_sol_air_dT_K"]
    inf = BASIS["infiltration_ach"]["summer"] * vol / 3600 * 1.2 * 1006 * dts
    sens = (sol + cond + inf) / 1000
    cool = sens * (1 + al["fcu_latent"])
    return {"orientation": orient, "facade_width_m": round(width, 2), "glass_m2": round(a_g, 2),
            "spandrel_m2": round(a_s, 2), "heating_kW": round(heat, 3), "cooling_sens_kW": round(sens, 3),
            "cooling_total_kW": round(cool, 3),
            "q_chw_ls": round(flow_ls(cool, "CHW"), 4), "q_lthw_ls": round(flow_ls(heat, "LTHW"), 4)}


FCU_SIZES = [(1.5, "FCU-1", 0.9), (2.5, "FCU-2", 1.1), (3.5, "FCU-3", 1.3), (5.0, "FCU-4", 1.5), (99, "FCU-5", 1.7)]


def fcu_size(cool_kw):
    for cap, name, length in FCU_SIZES:
        if cool_kw <= cap:
            return name, cap, length
    return FCU_SIZES[-1][1:]


def ahu_coil_loads(site, q_sa_ls):
    a, b = BASIS["ahu"], BASIS["indoor"]
    gross = 16.8 * 67.2 + (25.05 - 16.8) * 16.8          # wing + half link (west/east halves identical)
    net = gross * a["net_to_gross"]
    persons = net / a["occupancy_m2_person"] * len(site.occ)
    q_oa = min(q_sa_ls, persons * a["outdoor_air_L_s_person"])
    x = q_oa / q_sa_ls
    m = q_sa_ls / 1000 * 1.2                                    # kg/s
    w_o, w_r = hum_ratio_wb(31.0, 22.0), hum_ratio_rh(a["return_air_C"], a["return_rh_pct"] / 100)
    h_mix = x * enthalpy(31.0, w_o) + (1 - x) * enthalpy(a["return_air_C"], w_r)
    t_mix = x * 31.0 + (1 - x) * a["return_air_C"]
    w_off = hum_ratio_rh(a["off_coil_cooling_C"], a["off_coil_rh_pct"] / 100)
    h_off = enthalpy(a["off_coil_cooling_C"], w_off)
    cool = m * (h_mix - h_off)
    t_mix_w = x * -22.0 + (1 - x) * b["winter_C"]
    heat = m * 1.006 * (a["supply_heating_C"] - t_mix_w)
    return {"supply_air_ls": q_sa_ls, "outdoor_air_ls": round(q_oa, 0), "oa_fraction": round(x, 3),
            "persons_served": round(persons, 0), "mixed_air_summer_C": round(t_mix, 2),
            "mixed_air_enthalpy_kJ_kg": round(h_mix, 2), "off_coil_enthalpy_kJ_kg": round(h_off, 2),
            "mixed_air_winter_C": round(t_mix_w, 2),
            "cooling_coil_kW": round(cool, 1), "heating_coil_kW": round(heat, 1),
            "q_chw_ls": round(flow_ls(cool, "CHW"), 3), "q_lthw_ls": round(flow_ls(heat, "LTHW"), 3),
            "note": "no heat recovery: mixed air below 0 C in winter - frost protection / heat recovery "
                    "recommended (would reduce the heating coil duty substantially)"}


# =============================================================================
# 5. ELEMENT SPECIFICATIONS, DESIGN STATE, GENERATOR PRIMITIVES
# =============================================================================
class Spec:
    __slots__ = ("key", "cls", "typ", "sym", "sys", "level", "wing", "net", "dn", "flow", "length",
                 "parent", "path", "build", "mats", "coll", "extra", "group", "excl", "ports", "size",
                 "draw", "fam", "loc")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))
        self.extra = self.extra or {}
        self.excl = self.excl or set()
        self.ports = self.ports or []


class Design:
    """Everything the correction rounds may change. REV0 = defaults."""

    def __init__(self):
        self.rule = "rev0"                 # pipe sizing rule for every section
        self.dn = {}                       # (run key, section) -> DN set by a correction
        self.hops = defaultdict(list)      # bundle key -> [(d0, d1)] plan distances along the centre line
        self.fcu_shift = {}                # FCU key -> shift along its strip (m)
        self.sup_rule = "rev0"             # 'rev0' = uniform 3.0 m first-pass spacing, 'code' = by DN
        self.sup_forbid = defaultdict(list)  # support line -> [(a0, a1)] along-intervals kept clear (obstacles)
        self.sup_side = {}                 # plant support line -> arm side override (+1 / -1)
        self.sup_forbid_hard = defaultdict(list)  # support line -> intervals where no hanger of any kind fits
        self.bwo = {}                      # Stage 1 object -> [opening boxes] (proposed builder's work)
        self.aav = defaultdict(list)       # run key -> extra air-vent plan points
        self.valve_shift = {}              # valve feature key -> shift (m)
        self.log = []

    def copy(self):
        d = Design()
        d.rule, d.dn = self.rule, dict(self.dn)
        d.hops = defaultdict(list, {k: list(v) for k, v in self.hops.items()})
        d.fcu_shift, d.sup_rule = dict(self.fcu_shift), self.sup_rule
        d.sup_forbid = defaultdict(list, {k: list(v) for k, v in self.sup_forbid.items()})
        d.sup_side = dict(self.sup_side)
        d.sup_forbid_hard = defaultdict(list, {k: list(v) for k, v in self.sup_forbid_hard.items()})
        d.bwo = {k: [list(b) for b in v] for k, v in self.bwo.items()}
        d.aav = defaultdict(list, {k: list(v) for k, v in self.aav.items()})
        d.valve_shift, d.log = dict(self.valve_shift), list(self.log)
        return d


VALVE_INFO = {
    # type: (class, plan symbol, cad suffix)
    "Isolation Valve (Ball)": ("Pipe Accessory", "VALVE_ISO", "VALV"),
    "Isolation Valve (Butterfly)": ("Pipe Accessory", "VALVE_ISO", "VALV"),
    "Balancing Valve (DRV)": ("Pipe Accessory", "VALVE_BAL", "VALV"),
    "Control Valve (2-Port PICV)": ("Pipe Accessory", "VALVE_CTRL", "VALV"),
    "Check Valve": ("Pipe Accessory", "VALVE_CHK", "VALV"),
    "Strainer": ("Pipe Accessory", "STRAINER", "VALV"),
    "Flexible Connector": ("Pipe Accessory", "FLEX", "VALV"),
    "Automatic Air Vent": ("Pipe Accessory", "AAV", "VALV"),
    "Drain Valve": ("Pipe Accessory", "DRAIN", "VALV"),
    "Lockshield Valve": ("Pipe Accessory", "VALVE_ISO", "VALV"),
    "Pump (Twin-Head Inline)": ("Mechanical Equipment", "PUMP", "EQPM"),
    "Air & Dirt Separator": ("Mechanical Equipment", "SEPARATOR", "EQPM"),
}


def valve_len(typ, dn):
    od = pipe_od(dn)
    return {"Isolation Valve (Ball)": 0.05 + 2.0 * od, "Isolation Valve (Butterfly)": 0.07 + 0.25 * od,
            "Balancing Valve (DRV)": 0.06 + 2.4 * od, "Control Valve (2-Port PICV)": 0.06 + 2.2 * od,
            "Check Valve": 0.06 + 1.8 * od, "Strainer": 0.08 + 2.6 * od, "Flexible Connector": 0.12 + 0.6 * od,
            "Automatic Air Vent": 0.05 + 1.0 * od, "Drain Valve": 0.05 + 1.0 * od,
            "Lockshield Valve": 0.05 + 2.0 * od,
            "Pump (Twin-Head Inline)": 0.35 + 3.0 * od, "Air & Dirt Separator": 0.20 + 2.2 * od}[typ]


def handle_dir(u):
    return Vector((0, 0, 1)) if abs(u.z) < 0.9 else Vector((1, 0, 0))


def draw_valve(geo, typ, c, u, dn, w, outdoor_ins=0.0):
    """Valve / inline accessory geometry. Material slots: 0 body (system colour),
    1 insulation, 2 handle/handwheel, 3 actuator/motor, 4 flange steel."""
    od = pipe_od(dn)
    rs = od / 2
    L = valve_len(typ, dn)
    a, b = c - u * L / 2, c + u * L / 2
    v = u.cross(w).normalized()
    big = dn >= 65
    env = geo.env

    def flanges():
        if big:
            rf = rs + 0.05 + 0.15 * od
            geo.disc(a + u * 0.011, u, rf, 0.022, mat=4)
            geo.disc(b - u * 0.011, u, rf, 0.022, mat=4)
        else:
            geo.cyl(a, a + u * 0.012, rs * 1.36 + 0.008, mat=4)
            geo.cyl(b - u * 0.012, b, rs * 1.36 + 0.008, mat=4)

    if typ in ("Isolation Valve (Ball)", "Lockshield Valve"):
        geo.cyl(a, b, rs * 1.24 + 0.006, mat=0)
        flanges()
        if typ == "Isolation Valve (Ball)":
            h0 = c + w * (rs * 1.24 + 0.006)
            geo.cyl(h0, h0 + w * 0.02, 0.006, mat=2)
            lev = 0.10 + 1.5 * od
            geo.obox(h0 + w * 0.026 + u * lev * 0.35, u, v, lev / 2, 0.009, 0.006, mat=2)
        else:
            h0 = c + w * (rs * 1.24 + 0.006)
            geo.cyl(h0, h0 + w * 0.022, 0.010, mat=2)
    elif typ == "Isolation Valve (Butterfly)":
        geo.cyl(a, b, rs + 0.035, mat=0)
        flanges()
        rf = rs + 0.05 + 0.15 * od
        g0 = c + w * (rf + 0.01)
        geo.obox(g0 + w * 0.045, u, v, 0.05, 0.045, 0.045, mat=3)
        geo.disc(g0 + w * 0.12, w, 0.07 + 0.3 * od, 0.016, mat=2)
    elif typ == "Balancing Valve (DRV)":
        geo.cyl(a, b, rs * 1.4 + 0.008, mat=0)
        flanges()
        t = c + w * (rs * 1.8 + 0.05)
        geo.cyl(c, t, rs * 0.6 + 0.006, mat=0)
        geo.disc(t + w * 0.008, w, rs * 0.7 + 0.022, 0.014, mat=2)
    elif typ == "Control Valve (2-Port PICV)":
        geo.cyl(a, b, rs * 1.4 + 0.008, mat=0)
        flanges()
        a0 = c + w * (rs * 1.2)
        geo.cyl(a0, a0 + w * (0.10 + 0.8 * rs), 0.03 + 0.5 * rs, mat=3)
    elif typ == "Check Valve":
        geo.cyl(a, b, rs * 1.44 + 0.008, mat=0)
        flanges()
    elif typ == "Strainer":
        geo.cyl(a, b, rs * 1.32 + 0.006, mat=0)
        flanges()
        d = (u * 0.45 - w).normalized()
        geo.cyl(c, c + d * (1.8 * rs + 0.05), rs * 0.84 + 0.006, mat=0)
    elif typ == "Flexible Connector":
        geo.cyl(a, b, rs * 1.08, mat=4)
        for k in (0.3, 0.5, 0.7):
            p = a + u * (L * k)
            geo.cyl(p - u * 0.012, p + u * 0.012, rs * 1.25 + 0.012, mat=0)
        flanges()
    elif typ in ("Automatic Air Vent", "Drain Valve"):
        geo.cyl(a, b, rs + outdoor_ins, mat=1 if outdoor_ins else 0)
        if not env:
            geo.cyl(a, b, rs, mat=0)
        s = w if typ == "Automatic Air Vent" else -w
        t0 = c + s * (rs + outdoor_ins)
        geo.cyl(t0 - s * 0.01, t0 + s * 0.05, 0.012, mat=4)
        geo.cyl(t0 + s * 0.05, t0 + s * 0.11, 0.024, mat=0 if typ == "Automatic Air Vent" else 2)
    elif typ == "Pump (Twin-Head Inline)":
        hx, hy, hz = L * 0.36, 0.11 + 1.25 * rs * 2, 0.09 + 1.0 * rs * 2
        geo.obox(c, u, v, hx, hy, hz, mat=0)
        geo.cyl(a, c - u * hx, rs, mat=0)
        geo.cyl(c + u * hx, b, rs, mat=0)
        flanges()
        hm = 0.28 + 1.4 * od
        rm = 0.065 + 0.35 * od
        for sgn in (-1, 1):
            m0 = c + w * hz + v * (sgn * hy * 0.48)
            geo.cyl(m0, m0 + w * hm, rm, mat=3)
            geo.cyl(m0 + w * hm, m0 + w * (hm + 0.04), rm * 0.8, mat=2)
    elif typ == "Air & Dirt Separator":
        rv = 2.5 * rs + 0.03
        hv = 0.25 + 3.0 * rs
        geo.cyl(c - w * hv, c + w * hv, rv, mat=0)
        geo.cyl(a, b, rs, mat=0)
        flanges()
        geo.cyl(c + w * hv, c + w * (hv + 0.10), 0.025, mat=4)


def draw_pipe(geo, a, b, dn, fam, outdoor, insulated=True, joints=False):
    rs = pipe_od(dn) / 2
    ro = r_out(fam, dn, outdoor)
    if insulated:
        geo.cyl(a, b, ro, mat=1)
        if not geo.env:
            geo.cyl(a, b, rs, mat=0)
    else:
        geo.cyl(a, b, rs, mat=0)
    if joints and not geo.env and dn >= 65:
        u = (b - a)
        L = u.length
        if L > 6.2:
            u /= L
            k = 6.0
            while k < L - 0.3:
                p = a + u * k
                geo.cyl(p - u * 0.03, p + u * 0.03, ro + 0.006, mat=4)
                k += 6.0


# =============================================================================
# 6. OBSTACLES (Stage 1 evaluated solids + active Stage 2.1 ductwork)
# =============================================================================
def mesh_world(ob, evaluated):
    """World vertices and loop triangles (correct triangulation of concave n-gons)."""
    oe = ob.evaluated_get(bpy.context.evaluated_depsgraph_get()) if evaluated else ob
    me = oe.to_mesh() if evaluated else ob.data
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
        if evaluated:
            oe.to_mesh_clear()


def bbox_of(verts):
    xs, ys, zs = zip(*verts)
    return [min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)]


def hvac_active_objects():
    out = []
    root = bpy.data.collections.get(HVAC_ROOT)
    if not root:
        return out
    for c in root.children_recursive:
        if c.name.startswith(HVAC_EXCLUDE):
            continue
        for ob in c.objects:
            if ob.type == "MESH" and len(ob.data.polygons):
                out.append(ob)
    return out


class Obstacles:
    def __init__(self):
        self.items = []                     # [name, kind, bbox, bvh, category]
        self.index = {}
        self.gh = GridHash(3.0)

    def _add(self, ob, kind):
        verts, polys = mesh_world(ob, evaluated=(kind == "S1"))
        if not polys:
            return
        rec = [ob.name, kind, bbox_of(verts), BVHTree.FromPolygons(verts, polys),
               ob.get("BIM_Category", "") or ob.get("HVAC_type", "")]
        if ob.name in self.index:
            self.items[self.index[ob.name]] = rec
        else:
            self.index[ob.name] = len(self.items)
            self.items.append(rec)
            self.gh.insert(self.index[ob.name], rec[2])

    def build(self):
        bpy.context.view_layer.update()
        n1 = 0
        for ob in bpy.data.collections[STAGE1_ROOT].all_objects:
            if ob.type != "MESH" or ob.display_type in {"WIRE", "BOUNDS"} or not len(ob.data.polygons):
                continue
            self._add(ob, "S1")
            n1 += 1
        hv = hvac_active_objects()
        for ob in hv:
            self._add(ob, "HVAC")
        return n1, len(hv)

    def refresh(self, names):
        bpy.context.view_layer.update()
        for nm in names:
            ob = bpy.data.objects.get(nm)
            if ob:
                self._add(ob, "S1")

    def query(self, bb, margin=0.0):
        q = [bb[0] - margin, bb[1] - margin, bb[2] - margin, bb[3] + margin, bb[4] + margin, bb[5] + margin]
        return [self.items[i] for i in self.gh.query(q) if aabb_hit(self.items[i][2], q)]

    def soffit(self, x, y, z, zmax):
        """First structural surface above (x, y, z): hanger rods end there."""
        best = zmax
        for name, kind, bb, bvh, cat in self.query([x, y, z, x, y, zmax], 0.01):
            if kind != "S1":
                continue
            hit = bvh.ray_cast(Vector((x, y, z)), Vector((0, 0, 1)), zmax - z)
            if hit[0] is not None and hit[0].z < best:
                best = hit[0].z
        return best


# =============================================================================
# 7. GENERATOR: runs (pipes, fittings, valves), equipment, supports
# =============================================================================
def poly_project(V, p, plan=True):
    """Distance along polyline V of the point nearest to p (plan or 3D)."""
    best, bs, s = 1e9, 0.0, 0.0
    for j in range(len(V) - 1):
        a, b = V[j], V[j + 1]
        if plan:
            a2, b2, p2 = Vector((a.x, a.y, 0)), Vector((b.x, b.y, 0)), Vector((p.x, p.y, 0))
        else:
            a2, b2, p2 = a, b, p
        d = b2 - a2
        L2 = d.length_squared
        L = (b - a).length
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (p2 - a2).dot(d) / L2))
        dist = (a2 + d * t - p2).length
        if not plan or L2 > 1e-12:
            if dist < best - 1e-9:
                best, bs = dist, s + t * L
        s += L
    return bs


class Gen:
    def __init__(self, site, design, obs, loads):
        self.site, self.d, self.obs, self.loads = site, design, obs, loads
        self.specs, self.by_key = [], {}
        self.taps, self.runs, self.bundles = {}, {}, []
        self.conflicts, self.connections, self.fcus, self.equipment = [], [], [], []
        self.bwo_candidates = {}
        self.plant_q, self.headers, self.bundle_info, self.supports = {}, {}, {}, []

    # ------------------------------------------------------------------ util
    def level_of(self, z):
        lv = self.site.levels
        if z >= self.site.roof - 0.3:
            return "RF"
        for i in range(len(lv) - 1):
            if lv[i]["elevation"] - 1e-6 <= z < lv[i + 1]["elevation"]:
                return lv[i]["code"]
        return lv[0]["code"]

    def add(self, **kw):
        s = Spec(**kw)
        if s.key in self.by_key:
            raise RuntimeError("duplicate key " + s.key)
        s.draw = len(self.specs)
        self.specs.append(s)
        self.by_key[s.key] = s
        return s

    def soffit(self, x, y, z):
        return self.obs.soffit(x, y, z, z + 4.0)

    # ------------------------------------------------------------------ runs
    def run(self, key, sys, pts, q0, parent, wing, net, loc, feats=(), end=None, outdoor=False,
            level=None, coll=None, dn_fix=None, group=None, branch_dn=None, end_port=None):
        """Build one pipe run along an orthogonal polyline pts = [(Vector, name)].
        feats: dicts with kind tap|valve and plan/3D point 'at'. end: None (open end at
        an equipment port), 'cap', or ('turn', dir, name) = final elbow into a branch."""
        fam = fam_of(sys)
        od = outdoor if callable(outdoor) else (lambda p, _o=outdoor: _o)
        V = [Vector(p) for p, _ in pts]
        names = [n for _, n in pts]
        taps_in = sorted([f for f in feats if f["kind"] == "tap"], key=lambda f: f.get("order", 0))
        # flows per section (q0 then minus each tap in path order, computed after projection)
        cum = [0.0]
        for j in range(len(V) - 1):
            cum.append(cum[-1] + (V[j + 1] - V[j]).length)

        fl = []
        for f in feats:
            s = poly_project(V, Vector(f["at"]), plan=f.get("plan", False))
            s += self.d.valve_shift.get(key + "|" + f["name"], 0.0)
            fl.append([s, f])
        taps = sorted([x for x in fl if x[1]["kind"] == "tap"], key=lambda x: x[0])
        flows = [q0]
        for s, f in taps:
            flows.append(max(0.0, flows[-1] - f["q"]))
        dns = []
        for k, q in enumerate(flows):
            dn = dn_fix or self.d.dn.get((key, k)) or size_pipe(max(q, 1e-5), fam, self.d.rule)
            dns.append(dn)
        tap_s = [s for s, _ in taps]

        def sec(s):
            return sum(1 for t in tap_s if t < s - 1e-6)
        if end and end[0] == "turn":
            dn_e = dns[-1]
            R = elbow_r(fam, dn_e, od(V[-1]))
            V.append(V[-1] + Vector(end[1]).normalized() * R)
            names.append(end[2] + "~")
            cum.append(cum[-1] + R)
        n = len(V)
        L = cum[-1]

        def at(s):
            s = max(0.0, min(L, s))
            for j in range(n - 1):
                if s <= cum[j + 1] + 1e-9:
                    seg = V[j + 1] - V[j]
                    ln = cum[j + 1] - cum[j]
                    return V[j] + (seg * ((s - cum[j]) / ln) if ln > 1e-9 else Vector())
            return V[-1].copy()

        def dir_at(s):
            for j in range(n - 1):
                if s <= cum[j + 1] + 1e-9 and cum[j + 1] - cum[j] > 1e-9:
                    return (V[j + 1] - V[j]).normalized()
            return (V[-1] - V[-2]).normalized()

        nodes = []
        for j in range(1, n - 1):
            dn = dns[sec(cum[j])]
            R = elbow_r(fam, dn, od(V[j]))
            nodes.append([cum[j] - R, cum[j] + R, "elbow", names[j], {"j": j, "dn": dn, "R": R}])
        for k, (s, f) in enumerate(taps):
            dn_run = dns[k]
            dn_b = f.get("dn_b") or dn_run
            ro_b = r_out(fam, dn_b, od(at(s)))
            Lt = max(0.07, 2 * (ro_b + 0.018))
            nodes.append([s - Lt / 2, s + Lt / 2, "tee", f["name"], {"dn": dn_run, "dn_b": dn_b, "f": f, "Lt": Lt}])
            if k + 1 < len(dns) and dns[k + 1] != dn_run:
                r1, r2 = r_out(fam, dn_run, od(at(s))), r_out(fam, dns[k + 1], od(at(s)))
                Lr = max(0.08, 2.5 * abs(r1 - r2) + 0.04)
                nodes.append([s + Lt / 2, s + Lt / 2 + Lr, "reducer", "R" + f["name"],
                              {"a": dn_run, "b": dns[k + 1]}])
        for s, f in fl:
            if f["kind"] == "valve":
                dn = dns[sec(s)]
                Lv = valve_len(f["typ"], dn)
                nodes.append([s - Lv / 2, s + Lv / 2, "valve", f["name"], {"dn": dn, "f": f}])
        if end == "cap":
            dn = dns[-1]
            nodes.append([L - 0.03, L, "cap", "CAP", {"dn": dn}])
        nodes.sort(key=lambda x: (x[0], x[1]))
        rec = {"key": key, "sys": sys, "fam": fam, "V": V, "names": names, "cum": cum, "L": L, "dns": dns,
               "flows": flows, "tap_s": tap_s, "keys": [], "nodes": nodes, "net": net, "end": end,
               "level": level, "loc": loc, "group": group}
        self.runs[key] = rec

        def lvl(p):
            return level or self.level_of(p.z)

        def col(lv_code):
            if coll:
                return coll
            if loc in ("RISER",):
                return "ROOF" if lv_code == "RF" else "RISER"
            if loc in ("ROOF", "PLANT"):
                return loc
            return (lv_code, "HTG" if is_heating(sys) else "CHW")

        prev = [parent]
        common = dict(sys=sys, wing=wing, net=net, fam=fam, group=group, loc=loc)

        def emit(k, cls, typ, sym, dn, q, length, path, build, mats, size, extra=None):
            mid = sum(path, Vector()) / len(path)
            lv = lvl(mid)
            extra = dict(extra or {})
            extra["outdoor"] = bool(od(mid))
            sp = self.add(key=k, cls=cls, typ=typ, sym=sym, dn=dn, flow=round(q, 4), length=round(length, 4),
                          parent=prev[0], path=[tuple(p) for p in path], build=build, mats=mats,
                          coll=col(lv), level=lv, size=size, extra=extra or {}, **common)
            prev[0] = k
            rec["keys"].append(k)
            return sp

        pm = ["P:" + sys, "I:" + sys, "HANDLE", "ACT", "STEEL"]
        cursor, last = 0.0, "S"
        for nd in nodes:
            s0, s1, kind, nm, data = nd
            if s0 < cursor - 1e-4:
                self.conflicts.append({"run": key, "node": nm, "overlap_m": round(cursor - s0, 4)})
            if s0 - cursor > 0.002:
                a, b = at(cursor), at(s0)
                dn = dns[sec((cursor + s0) / 2)]
                q = flows[sec((cursor + s0) / 2)]
                o_ = od((a + b) / 2)
                emit(f"{key}|P|{last}>{nm}", "Pipe", "Pipe", "PIPE", dn, q, (b - a).length, [a, b],
                     (lambda g, a=a, b=b, dn=dn, o_=o_: draw_pipe(g, a, b, dn, fam, o_, joints=True)),
                     pm, fmt_dn(dn), {"fluid": fam, "section": sec((cursor + s0) / 2)})
            if kind == "elbow":
                j, R, dn = data["j"], data["R"], data["dn"]
                ui, uo = (V[j] - V[j - 1]).normalized(), (V[j + 1] - V[j]).normalized()
                if abs(ui.dot(uo)) > 1e-3:
                    self.conflicts.append({"run": key, "node": nm, "issue": "non-orthogonal corner"})
                C = V[j] - ui * R + uo * R
                rs, ro = pipe_od(dn) / 2, r_out(fam, dn, od(V[j]))

                def bld(g, C=C, e1=-uo, e2=ui, R=R, rs=rs, ro=ro):
                    g.bend(C, e1, e2, R, ro, mat=1)
                    if not g.env:
                        g.bend(C, e1, e2, R, rs, mat=0)
                q = flows[sec(cum[j])]
                emit(f"{key}|{nm}", "Pipe Fitting", "Elbow 90", "ELBOW", dn, q, math.pi / 2 * R,
                     [V[j] - ui * R, V[j], V[j] + uo * R], bld, pm, fmt_dn(dn), {"bend_radius_m": round(R, 3)})
            elif kind == "tee":
                s = (s0 + s1) / 2
                Pt, u, d = at(s), dir_at(s), Vector(data["f"]["dir"]).normalized()
                dn, dnb, Lt = data["dn"], data["dn_b"], data["Lt"]
                o_ = od(Pt)
                ro, rs = r_out(fam, dn, o_), pipe_od(dn) / 2
                rob, rsb = r_out(fam, dnb, o_), pipe_od(dnb) / 2
                Lb = ro + 0.03

                def bld(g, Pt=Pt, u=u, d=d, Lt=Lt, Lb=Lb, ro=ro, rs=rs, rob=rob, rsb=rsb):
                    g.cyl(Pt - u * Lt / 2, Pt + u * Lt / 2, ro, mat=1)
                    g.cyl(Pt, Pt + d * Lb, rob, mat=1)
                    if not g.env:
                        g.cyl(Pt - u * Lt / 2, Pt + u * Lt / 2, rs, mat=0)
                        g.cyl(Pt, Pt + d * Lb, rsb, mat=0)
                q = flows[sec(s - 1e-4)]
                tk = f"{key}|T|{nm}"
                emit(tk, "Pipe Fitting", "Tee", "TEE", dn, q, Lt, [Pt - u * Lt / 2, Pt, Pt + u * Lt / 2], bld, pm,
                     f"{fmt_dn(dn)} / {fmt_dn(dnb)}", {"branch_dn": dnb, "branch_flow_ls": round(data["f"]["q"], 4)})
                self.taps[(key, nm)] = {"key": tk, "point": Pt + d * Lb, "dir": d, "dn": dnb, "q": data["f"]["q"]}
            elif kind == "reducer":
                a, b = at(s0), at(s1)
                da, db = data["a"], data["b"]

                o_ = od(a)

                def bld(g, a=a, b=b, da=da, db=db, o_=o_):
                    g.cone(a, b, r_out(fam, da, o_), r_out(fam, db, o_), mat=1)
                    if not g.env:
                        g.cone(a, b, pipe_od(da) / 2, pipe_od(db) / 2, mat=0)
                q = flows[sec(s1 + 1e-4)]
                emit(f"{key}|{nm}", "Pipe Fitting", "Reducer", "REDUCER", db, q, (b - a).length, [a, b], bld, pm,
                     f"{fmt_dn(da)}x{fmt_dn(db)}", {"from_dn": da, "to_dn": db})
            elif kind == "valve":
                s = (s0 + s1) / 2
                c, u = at(s), dir_at(s)
                f, dn = data["f"], data["dn"]
                w = Vector(f["w"]) if f.get("w") else handle_dir(u)
                typ = f["typ"]
                cls_, sym, _ = VALVE_INFO[typ]
                ins = (r_out(fam, dn, od(c)) - pipe_od(dn) / 2) if typ in ("Automatic Air Vent", "Drain Valve") else 0.0
                q = flows[sec(s)]
                emit(f"{key}|V|{nm}", cls_, typ, sym, dn, q, s1 - s0, [c - u * (s1 - s0) / 2, c + u * (s1 - s0) / 2],
                     (lambda g, typ=typ, c=c, u=u, dn=dn, w=w, ins=ins: draw_valve(g, typ, c, u, dn, w, ins)),
                     pm, fmt_dn(dn), dict(f.get("extra", {})))
            elif kind == "cap":
                a, b = at(s0), at(s1)
                dn = data["dn"]
                o_ = od(a)
                emit(f"{key}|CAP", "Pipe Fitting", "End Cap", "END_CAP", dn, 0.0, (b - a).length, [a, b],
                     (lambda g, a=a, b=b, dn=dn, o_=o_: g.cyl(a, b, r_out(fam, dn, o_), mat=1)), pm, fmt_dn(dn))
            cursor, last = max(cursor, s1), nm
        if L - cursor > 0.002:
            a, b = at(cursor), at(L)
            dn, q = dns[-1], flows[-1]
            o_ = od((a + b) / 2)
            emit(f"{key}|P|{last}>E", "Pipe", "Pipe", "PIPE", dn, q, (b - a).length, [a, b],
                 (lambda g, a=a, b=b, dn=dn, o_=o_: draw_pipe(g, a, b, dn, fam, o_, joints=True)), pm, fmt_dn(dn),
                 {"fluid": fam, "section": len(dns) - 1})
        rec["end_point"] = V[-1].copy()
        rec["last_key"] = prev[0]
        if end and end[0] == "turn":
            self.taps[(key, end[2])] = {"key": prev[0], "point": V[-1].copy(), "dir": Vector(end[1]).normalized(),
                                        "dn": dns[-1], "q": flows[-1]}
        if end_port:
            self.connections.append({"run": key, "end": "end", "equipment": end_port[0], "port": end_port[1],
                                     "point": tuple(V[-1]), "element": prev[0]})
            if not end_port[0].startswith("HVAC:"):
                for k_ in rec["keys"][-2:]:
                    self.by_key[k_].extra["touch_eq"] = end_port[0]
        return rec


# =============================================================================
# 8. LAYOUT DATA (SW quadrant / west plant templates, mirrored to the others)
# =============================================================================
QUADS = ("SW", "NW", "SE", "NE")
WING = {"SW": "W", "NW": "W", "SE": "E", "NE": "E"}
LANES = ("HWF", "HWR", "CHWF", "CHWR")            # p1..p4 (p1 nearest the facade)
RISER_X = {"HWF": 12.95, "HWR": 13.17, "CHWF": 13.48, "CHWR": 13.80}
RISER_Y = 0.985                                   # free south strip of the MS riser
HEADER_X = {"CHWR": 7.4, "CHWF": 7.8, "HWR": 8.2, "HWF": 8.6}
HEADER_Y = (29.6, 37.6)                           # header ports (south / north)
Z_ROOF = 24.85                                    # roof pipework axis
Y_RS = 0.2                                        # roof lanes along the south parapet
Y_S = 0.08                                        # floor south strip centre line
X_E = 16.175                                      # courtyard (east) strip of the west wing
X_WN = 15.10                                      # W bundle north stretch beside the MS riser
Y_L = 25.84                                       # link south strip
Y_SS = 0.55                                       # spur south strip
Y_TW = 0.50                                       # W bundle take-off tees (in front of the riser south wall)
Y_EXIT = 0.41                                     # riser-exit trapeze (E and W bundle north-south stretches)
BEAM_W = 0.40                                     # Stage 1 beam width (grid-line beams)
WEST_STRIP = 0.42                                 # west strip: outer lane face x
BUNDLE_GAP = 0.035                                # clear gap between insulated lanes
ROOF_GAP = 0.03
ROD_MARGIN = 0.04
SUP_CLEAR = 0.08                                  # support centre to obstacle extent along the line
FCU_W, FCU_H, FCU_TAP, FCU_LEAD = 0.60, 0.27, 0.10, 0.55
FCU_DEF = [  # name, bundle, centre-line segment, bay centre coordinate (local), local facade, facade width
    ("E1", "E", 1, 4.2, "E", 8.4), ("E2", "E", 1, 12.6, "E", 8.4), ("E3", "E", 1, 21.0, "E", 8.4),
    ("L1", "E", 2, 20.925, "S", 8.25),
    ("W2", "W", 3, 12.6, "W", 8.4), ("W3", "W", 3, 21.0, "W", 8.4), ("W4", "W", 3, 29.4, "W", 8.4),
    ("W1", "SP", 0, 4.2, "W", 8.4), ("S1", "SP", 1, 4.2, "S", 8.4),
]
BUNDLE_FCUS = {"E": ["E1", "E2", "E3", "L1"], "W": ["W2", "W3", "W4"], "SP": ["W1", "S1"]}
FLOOR_VALVES = {   # bundle: (segment, lane: [(type, along-coordinate absolute)])
    "E": (0, {"HWF": [("Isolation Valve (Ball)", 15.70)], "CHWF": [("Isolation Valve (Ball)", 15.70)],
              "HWR": [("Balancing Valve (DRV)", 15.55), ("Isolation Valve (Ball)", 15.80)],
              "CHWR": [("Balancing Valve (DRV)", 15.55), ("Isolation Valve (Ball)", 15.80)]}),
    "W": (1, {"HWF": [("Isolation Valve (Ball)", 1.50)], "CHWF": [("Isolation Valve (Ball)", 1.50)],
              "HWR": [("Balancing Valve (DRV)", 1.30), ("Isolation Valve (Ball)", 1.68)],
              "CHWR": [("Balancing Valve (DRV)", 1.30), ("Isolation Valve (Ball)", 1.68)]}),
    "SP": (0, {"HWF": [("Isolation Valve (Ball)", 6.80)], "CHWF": [("Isolation Valve (Ball)", 6.80)],
               "HWR": [("Balancing Valve (DRV)", 6.62), ("Isolation Valve (Ball)", 6.98)],
               "CHWR": [("Balancing Valve (DRV)", 6.62), ("Isolation Valve (Ball)", 6.98)]}),
}
WORLD_ORIENT = {("x", "E"): "W", ("x", "W"): "E", ("y", "N"): "S", ("y", "S"): "N"}


def world_orient(quad, o):
    if quad[1] == "E" and o in "EW":
        o = WORLD_ORIENT[("x", o)]
    if quad[0] == "N" and o in "NS":
        o = WORLD_ORIENT[("y", o)]
    return o


def lnorm(t):
    return Vector((-t.y, t.x)) if len(t) == 2 else Vector((-t.y, t.x, 0.0))


def offset_pts(V, offs):
    """Offset an orthogonal plan polyline. offs: scalar or per-segment list."""
    n = len(V)
    o = offs if isinstance(offs, (list, tuple)) else [offs] * (n - 1)
    T = [(V[k + 1] - V[k]).normalized() for k in range(n - 1)]
    N = [lnorm(t) for t in T]
    out = [V[0] + N[0] * o[0]]
    for k in range(1, n - 1):
        out.append(V[k] + N[k - 1] * o[k - 1] + N[k] * o[k])
    out.append(V[-1] + N[-1] * o[-1])
    return out


def lane_offsets(dns, gap, outdoor=False, order=LANES):
    rs = [r_out(fam_of(s), dns[s], outdoor) for s in order]
    W = sum(2 * r for r in rs) + gap * (len(rs) - 1)
    o, x = {}, -W / 2
    for s, r in zip(order, rs):
        o[s] = x + r
        x += 2 * r + gap
    return o, W


class Seg:
    """Along-coordinate frame of one straight centre-line segment (local plan)."""

    def __init__(self, a, b):
        self.a, self.b = Vector(a).to_2d(), Vector(b).to_2d()
        self.L = (self.b - self.a).length
        self.t = (self.b - self.a).normalized()
        self.n = lnorm(self.t)
        self.axis = "x" if abs(self.t.x) > 0.5 else "y"

    def along(self, coord):
        """Along-coordinate of an absolute x (or y) coordinate on this segment."""
        c0 = self.a.x if self.axis == "x" else self.a.y
        s = self.t.x if self.axis == "x" else self.t.y
        return (coord - c0) * s

    def coord(self, a):
        p = self.a + self.t * a
        return p.x if self.axis == "x" else p.y

    def pt(self, a, o=0.0):
        return self.a + self.t * a + self.n * o


# =============================================================================
# 9. EQUIPMENT GEOMETRY
# =============================================================================
def draw_fcu(geo, c, t, n, up, L, room_side, ceil_z, zf0, plenum_off=FCU_W / 2 - 0.05):
    """Concealed 4-pipe ceiling fan coil unit: casing, coil connection end,
    discharge plenum to a linear slot diffuser on the room side, filter, hangers."""
    hx, hy, hz = L / 2, FCU_W / 2, FCU_H / 2
    geo.obox(c, t, n, hx, hy, hz, mat=0)                                 # casing
    e = c - t * (hx + 0.012)
    geo.obox(e, t, n, 0.012, hy - 0.04, hz - 0.03, mat=1)               # coil header box
    s = room_side
    pz0, pz1 = ceil_z + 0.005, zf0
    pc = Vector((c.x, c.y, (pz0 + pz1) / 2)) + n * (s * (plenum_off + 0.05))
    pc = pc + t * 0.10
    geo.obox(pc, t, n, hx - 0.25, 0.05, (pz1 - pz0) / 2, mat=0)         # discharge plenum
    d = Vector((pc.x, pc.y, ceil_z - 0.008))
    geo.obox(d, t, n, hx - 0.20, 0.07, 0.012, mat=2)                    # slot diffuser
    f = c + t * (hx - 0.18) - up * (hz + 0.01) - n * (s * 0.06)
    geo.obox(f, t, n, 0.12, hy - 0.12, 0.012, mat=2)                    # return filter / grille


def draw_box_equipment(geo, x0, x1, y0, y1, z0, z1, mat=0):
    geo.box(x0, x1, y0, y1, z0, z1, mat=mat)


def draw_chiller(geo, x0, x1, y0, y1, z0, z1, P):
    """Air-cooled glycol chiller (local box x0..x1, y0..y1) mapped by P."""
    def B(a0, a1, b0, b1, c0, c1, m):
        p, q = P(a0, b0, c0), P(a1, b1, c1)
        geo.box(p.x, q.x, p.y, q.y, p.z, q.z, mat=m)
    B(x0, x1, y0, y1, z0 - 0.15 + geo.cut, z0, 4)                       # base frame / plinth
    B(x0, x1, y0 + 0.9, y1, z0, z0 + 1.3, 0)                            # compressor / evaporator section
    B(x0, x1, y0, y0 + 0.9, z0, z1 - 0.3, 2)                            # control panel end
    for k in range(4):                                                  # V-coil condenser modules
        ya = y0 + 0.9 + k * (y1 - y0 - 0.9) / 4
        yb = ya + (y1 - y0 - 0.9) / 4 - 0.04
        B(x0, x0 + 0.08, ya, yb, z0 + 1.3, z1 - 0.12, 1)
        B(x1 - 0.08, x1, ya, yb, z0 + 1.3, z1 - 0.12, 1)
        B(x0, x1, ya, yb, z1 - 0.12, z1 - 0.08, 0)
        cx, cy = (x0 + x1) / 2, (ya + yb) / 2
        a, b = P(cx, cy, z1 - 0.08), P(cx, cy, z1 + 0.10)
        geo.cyl(a, b, min(0.42, (yb - ya) / 2 - 0.04), seg=SEG_BIG, mat=3)   # fan guard


def draw_boilers(geo, x0, x1, y0, y1, z0, z1, P, n_mod):
    def B(a0, a1, b0, b1, c0, c1, m):
        p, q = P(a0, b0, c0), P(a1, b1, c1)
        geo.box(p.x, q.x, p.y, q.y, p.z, q.z, mat=m)
    B(x0, x1, y0, y1, z0 - 0.15 + geo.cut, z0, 4)
    L = (y1 - y0 - 0.6) / n_mod
    for k in range(n_mod):
        ya = y0 + 0.6 + k * L
        B(x0 + 0.15, x1 - 0.15, ya + 0.15, ya + L - 0.15, z0, z1 - 0.35, 0)      # boiler module (outdoor casing)
        B(x0 + 0.15, x0 + 0.20, ya + 0.35, ya + L - 0.35, z0 + 0.5, z1 - 0.6, 2)  # control door
        a, b = P((x0 + x1) / 2, ya + L / 2, z1 - 0.35), P((x0 + x1) / 2, ya + L / 2, z1 + 1.6)
        geo.cyl(a, b, 0.10, seg=SEG_SMALL, mat=4)                                 # flue
    B(x0 + 0.2, x1 - 0.2, y0, y0 + 0.6, z0, z0 + 1.0, 2)                        # cascade header / hydraulic module


def draw_phe(geo, x0, x1, y0, y1, z0, z1, P):
    def B(a0, a1, b0, b1, c0, c1, m):
        p, q = P(a0, b0, c0), P(a1, b1, c1)
        geo.box(p.x, q.x, p.y, q.y, p.z, q.z, mat=m)
    B(x0, x1, y0, y0 + 0.08, z0, z1, 4)                                 # pressure plate
    B(x0, x1, y1 - 0.08, y1, z0, z1, 4)                                 # frame plate (connections)
    B(x0 + 0.08, x1 - 0.08, y0 + 0.08, y1 - 0.08, z0 + 0.12, z1 - 0.12, 0)  # plate pack
    for xx in (x0 + 0.03, x1 - 0.03):                                   # tie bars
        for zz in (z0 + 0.05, z1 - 0.05):
            geo.cyl(P(xx, y0 - 0.05, zz), P(xx, y1 + 0.02, zz), 0.016, seg=8, mat=4)
    B(x0 + 0.1, x1 - 0.1, y0, y1, z0 - 0.10 + geo.cut, z0, 4)            # feet


def draw_vessel(geo, c, r, h, mat=0):
    geo.cyl(Vector((c.x, c.y, c.z)), Vector((c.x, c.y, c.z + h)), r, seg=SEG_BIG, mat=mat)
    for a in (0, 2.094, 4.189):
        p = Vector((c.x + 0.8 * r * math.cos(a), c.y + 0.8 * r * math.sin(a), c.z))
        geo.cyl(p - Vector((0, 0, c.z - 24.0 - geo.cut)), p, 0.02, seg=6, mat=4)


def draw_header(geo, a, b, dn, fam, stubs):
    """Distribution header (manifold): DN body, insulation, dished ends, stubs, AAV, drain."""
    u = (b - a).normalized()
    rs, ro = pipe_od(dn) / 2, r_out(fam, dn, True)
    geo.cyl(a, b, ro, mat=1)
    if not geo.env:
        geo.cyl(a, b, rs, mat=0)
    for p0, p1, dnb in stubs:
        geo.cyl(p0, p1, r_out(fam, dnb, True), mat=1)
        if not geo.env:
            geo.cyl(p0, p1, pipe_od(dnb) / 2, mat=0)
        d = (p1 - p0).normalized()
        geo.disc(p1 - d * 0.012, d, pipe_od(dnb) / 2 + 0.05 + 0.15 * pipe_od(dnb), 0.022, mat=4)
    m = (a + b) / 2
    geo.cyl(m + Vector((0, 0, ro - 0.01)), m + Vector((0, 0, ro + 0.10)), 0.014, seg=8, mat=4)   # AAV stem
    geo.cyl(m + Vector((0, 0, ro + 0.10)), m + Vector((0, 0, ro + 0.17)), 0.03, seg=8, mat=2)   # AAV
    q = m + u * 0.8
    geo.cyl(q - Vector((0, 0, ro - 0.01)), q - Vector((0, 0, ro + 0.12)), 0.014, seg=8, mat=4)  # drain


# =============================================================================
# 10. NETWORK GENERATION
# =============================================================================
EQ_MATS = ["EQ_BODY", "EQ_COIL", "EQ_PANEL", "EQ_FAN", "STEEL"]
UP = Vector((0, 0, 1))


def hvac_ahu_flows():
    """Supply air flow of each AHU from the Stage 2.1 element list (read only)."""
    out = {}
    t = bpy.data.texts.get("HBC_HVAC_Elements.json")
    if t:
        for e in json.loads(t.as_string())["elements"]:
            if e.get("type") == "Air Handling Unit":
                out[e["wing"]] = e.get("flow_ls") or 16560.0
    out.setdefault("W", 16560.0)
    out.setdefault("E", 16560.0)
    return out


def ahu_object(wing):
    for ob in hvac_active_objects():
        if ob.name.startswith(f"HVAC_AirHandlingUnit_SA-{wing}-RF"):
            return ob.name
    return None


def compute_loads(site):
    L = {"fcu": {}, "ahu": {}, "plant": {}}
    for q in QUADS:
        for i in site.occ:
            for name, b, k, c, o, w in FCU_DEF:
                ld = fcu_load(site, i, world_orient(q, o), w)
                model, cap, Lf = fcu_size(ld["cooling_total_kW"])
                ld.update(model=model, capacity_kW=cap, length_m=Lf)
                L["fcu"][(q, i, name)] = ld
    flows = hvac_ahu_flows()
    for wing in ("W", "E"):
        L["ahu"][wing] = ahu_coil_loads(site, flows[wing])
    al = BASIS["allowances"]
    for wing in ("W", "E"):
        f = [v for (q, i, n), v in L["fcu"].items() if WING[q] == wing]
        cool_t = sum(x["cooling_total_kW"] for x in f) + L["ahu"][wing]["cooling_coil_kW"]
        heat_t = sum(x["heating_kW"] for x in f) + L["ahu"][wing]["heating_coil_kW"]
        cool_d = cool_t * al["plant_diversity_cooling"] * (1 + al["pipe_heat_gain_loss"])
        heat_d = heat_t * (1 + al["pipe_heat_gain_loss"])
        mod = math.ceil(heat_d / 2 / 50.0) * 50.0
        L["plant"][wing] = {
            "fcu_count": len(f),
            "fcu_cooling_kW": round(sum(x["cooling_total_kW"] for x in f), 1),
            "fcu_heating_kW": round(sum(x["heating_kW"] for x in f), 1),
            "ahu_cooling_kW": L["ahu"][wing]["cooling_coil_kW"], "ahu_heating_kW": L["ahu"][wing]["heating_coil_kW"],
            "connected_cooling_kW": round(cool_t, 1), "connected_heating_kW": round(heat_t, 1),
            "design_cooling_kW": round(cool_d, 1), "design_heating_kW": round(heat_d, 1),
            "chiller_nominal_kW": math.ceil(cool_d / 25.0) * 25.0,
            "boiler_modules": 2, "boiler_module_kW": mod,
            "q_glycol_ls": round(flow_ls(math.ceil(cool_d / 25.0) * 25.0, "CHG"), 3),
            "q_primary_hw_ls": round(flow_ls(2 * mod, "PHW"), 3),
        }
    return L


def fcu_q(g, q, i, name, s):
    ld = g.loads["fcu"][(q, i, name)]
    return ld["q_chw_ls"] if fam_of(s) == "CHW" else ld["q_lthw_ls"]


def bundle_q(g, q, i, b, s):
    v = sum(fcu_q(g, q, i, n, s) for n in BUNDLE_FCUS[b])
    if b == "W":
        v += bundle_q(g, q, i, "SP", s)
    return v


def floor_q(g, q, i, s):
    return bundle_q(g, q, i, "E", s) + bundle_q(g, q, i, "W", s)


def dn_for(g, key, k, q, fam):
    return g.d.dn.get((key, k)) or size_pipe(max(q, 1e-5), fam, g.d.rule)


def add_equipment(g, key, typ, sys, wing, net, build, size, extra, ports, parent=None, level="RF",
                  coll="PLANT", loc="PLANT", mats=None, sym="EQUIP", flow=0.0, path=None, cls="Mechanical Equipment",
                  group=None, excl=None):
    sp = g.add(key=key, cls=cls, typ=typ, sym=sym, sys=sys, level=level, wing=wing, net=net, dn=None, flow=flow,
               length=0.0, parent=parent, path=path or [p["point"] for p in ports[:1]] or [(0, 0, 0)],
               build=build, mats=mats or EQ_MATS, coll=coll, size=size, extra=extra, fam="-", loc=loc,
               ports=ports, group=group or key, excl=excl)
    g.equipment.append(key)
    return sp


def mkport(name, p, d, dn, s):
    return {"name": name, "point": tuple(p), "dir": tuple(d), "dn": dn, "sys": s}


def port_of(g, eq_key, name):
    for p in g.by_key[eq_key].ports:
        if p["name"] == name:
            return Vector(p["point"])
    raise KeyError(eq_key + ":" + name)


def plant_run(g, key, s, local_pts, q0, parent_eq, start_port, wing, P, D, feats=(), end_port=None, dn_fix=None):
    pts = [(P(*p), f"V{j}") for j, p in enumerate(local_pts)]
    fl = []
    for f in feats:
        f = dict(f)
        f["at"] = tuple(P(*f["at"]))
        if f.get("dir"):
            f["dir"] = tuple(D(*f["dir"]))
        if f.get("w"):
            f["w"] = tuple(D(*f["w"]))
        fl.append(f)
    fl += [dict(x) for x in g.d.aav.get(key, [])]
    rec = g.run(key, s, pts, q0, parent_eq, wing, f"{wing}-{fam_of(s)}-PLANT", "PLANT", fl, end=None, outdoor=True,
                level="RF", coll="PLANT", dn_fix=dn_fix, group=key, end_port=end_port)
    g.connections.append({"run": key, "end": "start", "equipment": parent_eq, "port": start_port,
                          "point": tuple(pts[0][0]), "element": rec["keys"][0]})
    return rec


# ----------------------------------------------------------------------------- plant
def build_plant(g, wing):
    P, D = mirror_fn("S" + wing)
    pl = g.loads["plant"][wing]
    ahu = g.loads["ahu"][wing]
    qg, qp = pl["q_glycol_ls"], pl["q_primary_hw_ls"]
    q_chw = sum(floor_q(g, q, i, "CHWF") for q in QUADS if WING[q] == wing for i in g.site.occ) + ahu["q_chw_ls"]
    q_hw = sum(floor_q(g, q, i, "HWF") for q in QUADS if WING[q] == wing for i in g.site.occ) + ahu["q_lthw_ls"]
    g.plant_q[wing] = {"CHW": q_chw, "LTHW": q_hw, "CHG": qg, "PHW": qp}
    W = wing

    def box_build(fn, *args):
        return lambda geo: fn(geo, *args)

    # --- chiller and boiler cascade (network roots)
    ch = f"{W}|EQ|CH"
    add_equipment(g, ch, "Air-Cooled Glycol Chiller", "CHGF", W, f"{W}-CHG-PLANT",
                  box_build(draw_chiller, 0.8, 3.0, 19.0, 26.2, 24.15, 26.65, P),
                  f"{pl['chiller_nominal_kW']:.0f} kW",
                  {"tag": f"CH-{W}-01", "cooling_capacity_kW": pl["chiller_nominal_kW"], "glycol_flow_ls": qg,
                   "glycol": "propylene glycol 30 %", "temperatures": "6/12 C", "evaporator_dp_kPa": 45.0,
                   "refrigerant": "low-GWP (to be selected)", "design_load_kW": pl["design_cooling_kW"]},
                  [mkport("CHG_OUT", P(1.25, 26.2, 24.80), D(0, 1, 0), None, "CHGF"),
                   mkport("CHG_IN", P(2.55, 26.2, 24.85), D(0, 1, 0), None, "CHGR")],
                  path=[tuple(P(0.8, 19.0, 24.15)), tuple(P(3.0, 26.2, 26.65))])
    bc = f"{W}|EQ|BC"
    add_equipment(g, bc, "Condensing Boiler Cascade", "PHWF", W, f"{W}-PHW-PLANT",
                  box_build(draw_boilers, 0.8, 3.0, 41.0, 48.2, 24.15, 26.15, P, 2),
                  f"2 x {pl['boiler_module_kW']:.0f} kW",
                  {"tag": f"BC-{W}-01", "modules": 2, "module_kW": pl["boiler_module_kW"],
                   "heating_capacity_kW": 2 * pl["boiler_module_kW"], "primary_flow_ls": qp, "temperatures": "75/55 C",
                   "fuel": "natural gas (outdoor condensing modules)", "design_load_kW": pl["design_heating_kW"]},
                  [mkport("PHW_OUT", P(1.25, 41.0, 24.80), D(0, -1, 0), None, "PHWF"),
                   mkport("PHW_IN", P(2.55, 41.0, 24.85), D(0, -1, 0), None, "PHWR")],
                  path=[tuple(P(0.8, 41.0, 24.15)), tuple(P(3.0, 48.2, 26.15))])
    # --- plate heat exchangers
    phc = f"{W}|EQ|PHE-CHW"
    add_equipment(g, phc, "Plate Heat Exchanger", "CHWF", W, f"{W}-CHW-PLANT",
                  box_build(draw_phe, 4.6, 5.8, 26.6, 27.2, 24.10, 26.10, P), f"{pl['chiller_nominal_kW']:.0f} kW",
                  {"tag": f"PHE-CHW-{W}", "duty_kW": pl["chiller_nominal_kW"], "primary": "glycol 6/12 C",
                   "secondary": "CHW 7/13 C", "secondary_dp_kPa": BASIS["terminal_pressure_drops_kPa"]["phe_secondary"]},
                  [mkport("CHG_IN", P(4.85, 27.2, 25.70), D(0, 1, 0), None, "CHGF"),
                   mkport("CHG_OUT", P(4.85, 27.2, 24.85), D(0, 1, 0), None, "CHGR"),
                   mkport("CHW_OUT", P(5.55, 27.2, 25.70), D(0, 1, 0), None, "CHWF"),
                   mkport("CHW_IN", P(5.55, 27.2, 24.85), D(0, 1, 0), None, "CHWR")],
                  path=[tuple(P(4.6, 26.6, 24.10)), tuple(P(5.8, 27.2, 26.10))])
    phh = f"{W}|EQ|PHE-HW"
    add_equipment(g, phh, "Plate Heat Exchanger", "HWF", W, f"{W}-LTHW-PLANT",
                  box_build(draw_phe, 4.6, 5.8, 40.0, 40.6, 24.10, 26.10, P), f"{2 * pl['boiler_module_kW']:.0f} kW",
                  {"tag": f"PHE-HW-{W}", "duty_kW": 2 * pl["boiler_module_kW"], "primary": "75/55 C",
                   "secondary": "LTHW 60/40 C", "secondary_dp_kPa": BASIS["terminal_pressure_drops_kPa"]["phe_secondary"]},
                  [mkport("PHW_IN", P(4.85, 40.0, 25.70), D(0, -1, 0), None, "PHWF"),
                   mkport("PHW_OUT", P(4.85, 40.0, 24.85), D(0, -1, 0), None, "PHWR"),
                   mkport("HW_OUT", P(5.55, 40.0, 25.70), D(0, -1, 0), None, "HWF"),
                   mkport("HW_IN", P(5.55, 40.0, 24.85), D(0, -1, 0), None, "HWR")],
                  path=[tuple(P(4.6, 40.0, 24.10)), tuple(P(5.8, 40.6, 26.10))])
    BF, BAL, ISO = "Isolation Valve (Butterfly)", "Balancing Valve (DRV)", "Isolation Valve (Ball)"
    PUMP, CHK, STR, SEP, AAV = "Pump (Twin-Head Inline)", "Check Valve", "Strainer", "Air & Dirt Separator", "Automatic Air Vent"

    def V(typ, at, name, w=None, extra=None):
        f = {"kind": "valve", "typ": typ, "at": at, "name": name}
        if w:
            f["w"] = w
        if extra:
            f["extra"] = extra
        return f
    # --- glycol primary (chiller root)
    plant_run(g, f"{W}|CHGF|PRI", "CHGF", [(1.25, 26.2, 24.80), (1.25, 28.3, 24.80), (1.25, 28.3, 25.70),
                                          (4.85, 28.3, 25.70), (4.85, 27.2, 25.70)], qg, ch, "CHG_OUT", W, P, D,
              [V(BF, (1.25, 26.6, 24.80), "ISO1"), V(AAV, (3.0, 28.3, 25.70), "AAV1")], end_port=(phc, "CHG_IN"))
    ev_dn = 25
    plant_run(g, f"{W}|CHGR|PRI", "CHGR", [(2.55, 26.2, 24.85), (2.55, 27.6, 24.85), (4.85, 27.6, 24.85),
                                          (4.85, 27.2, 24.85)], qg, ch, "CHG_IN", W, P, D,
              [V(BF, (2.55, 26.45, 24.85), "ISO1"), V(CHK, (2.55, 26.98, 24.85), "CHK1"),
               V(PUMP, (3.25, 27.6, 24.85), "PUMP", extra={"tag": f"TP-CHG-{W}"}),
               V(STR, (4.08, 27.6, 24.85), "STR1"),
               {"kind": "tap", "at": (4.50, 27.6, 24.85), "dir": (0, 1, 0), "q": 0.0, "name": "TEV", "dn_b": ev_dn}],
              end_port=(phc, "CHG_OUT"))
    # --- boiler primary (boiler cascade root)
    plant_run(g, f"{W}|PHWF|PRI", "PHWF", [(1.25, 41.0, 24.80), (1.25, 38.9, 24.80), (1.25, 38.9, 25.70),
                                          (4.85, 38.9, 25.70), (4.85, 40.0, 25.70)], qp, bc, "PHW_OUT", W, P, D,
              [V(BF, (1.25, 40.6, 24.80), "ISO1"), V(AAV, (3.0, 38.9, 25.70), "AAV1")], end_port=(phh, "PHW_IN"))
    plant_run(g, f"{W}|PHWR|PRI", "PHWR", [(2.55, 41.0, 24.85), (2.55, 39.6, 24.85), (4.85, 39.6, 24.85),
                                          (4.85, 40.0, 24.85)], qp, bc, "PHW_IN", W, P, D,
              [V(BF, (2.55, 40.75, 24.85), "ISO1"), V(CHK, (2.55, 40.22, 24.85), "CHK1"),
               V(PUMP, (3.25, 39.6, 24.85), "PUMP", extra={"tag": f"TP-PHW-{W}"}),
               V(STR, (4.08, 39.6, 24.85), "STR1"),
               {"kind": "tap", "at": (4.50, 39.6, 24.85), "dir": (0, -1, 0), "q": 0.0, "name": "TEV", "dn_b": ev_dn}],
              end_port=(phh, "PHW_OUT"))
    # --- secondary CHW / LTHW (PHE roots) -> headers
    hf, hr = f"{W}|EQ|HDR-CHWF", f"{W}|EQ|HDR-CHWR"
    rf = plant_run(g, f"{W}|CHWF|PRI", "CHWF", [(5.55, 27.2, 25.70), (5.55, 30.4, 25.70), (7.8, 30.4, 25.70),
                                               (7.8, 30.4, Z_ROOF + 0.20)], q_chw, phc, "CHW_OUT", W, P, D,
                   [V(BF, (5.55, 27.45, 25.70), "ISO1", w=(1, 0, 0)), V(STR, (5.55, 28.02, 25.70), "STR1", w=(1, 0, 0)),
                    V(PUMP, (5.55, 29.02, 25.70), "PUMP", extra={"tag": f"TP-CHW-{W}"}),
                    V(CHK, (5.55, 29.80, 25.70), "CHK1")], end_port=(hf, "PLANT"))
    rr = plant_run(g, f"{W}|CHWR|PRI", "CHWR", [(5.55, 27.2, 24.85), (5.55, 27.7, 24.85), (6.55, 27.7, 24.85),
                                               (6.55, 31.2, 24.85), (HEADER_X["CHWR"] - 0.26, 31.2, 24.85)],
                   q_chw, phc, "CHW_IN", W, P, D,
                   [V(SEP, (6.55, 28.62, 24.85), "SEP", extra={"tag": f"AS-CHW-{W}"}),
                    {"kind": "tap", "at": (6.55, 29.62, 24.85), "dir": (-1, 0, 0), "q": 0.0, "name": "TEV", "dn_b": 32},
                    V(BF, (6.55, 30.55, 24.85), "ISO1", w=(1, 0, 0)), V(BF, (6.98, 31.2, 24.85), "ISO2", w=(0, -1, 0))],
                   end_port=(hr, "PLANT"))
    hf, hr = f"{W}|EQ|HDR-HWF", f"{W}|EQ|HDR-HWR"
    rf = plant_run(g, f"{W}|HWF|PRI", "HWF", [(5.55, 40.0, 25.70), (5.55, 37.0, 25.70), (8.6, 37.0, 25.70),
                                             (8.6, 37.0, Z_ROOF + 0.20)], q_hw, phh, "HW_OUT", W, P, D,
                   [V(BF, (5.55, 39.75, 25.70), "ISO1", w=(1, 0, 0)), V(STR, (5.55, 39.20, 25.70), "STR1", w=(1, 0, 0)),
                    V(PUMP, (5.55, 38.30, 25.70), "PUMP", extra={"tag": f"TP-HW-{W}"}),
                    V(CHK, (5.55, 37.62, 25.70), "CHK1")], end_port=(hf, "PLANT"))
    rr = plant_run(g, f"{W}|HWR|PRI", "HWR", [(5.55, 40.0, 24.85), (5.55, 39.5, 24.85), (6.55, 39.5, 24.85),
                                             (6.55, 36.4, 24.85), (6.55, 36.4, 25.40), (HEADER_X["HWR"], 36.4, 25.40),
                                             (HEADER_X["HWR"], 36.4, Z_ROOF + 0.20)], q_hw, phh, "HW_IN", W, P, D,
                   [V(SEP, (6.55, 38.62, 24.85), "SEP", extra={"tag": f"AS-HW-{W}"}),
                    {"kind": "tap", "at": (6.55, 37.70, 24.85), "dir": (-1, 0, 0), "q": 0.0, "name": "TEV", "dn_b": 32},
                    V(BF, (6.55, 39.05, 24.85), "ISO1", w=(1, 0, 0)), V(BF, (7.40, 36.4, 25.40), "ISO2", w=(0, 1, 0))],
                   end_port=(hr, "PLANT"))
    # --- distribution headers (manifolds)
    for s in ("CHWR", "CHWF", "HWR", "HWF"):
        fam = fam_of(s)
        x = HEADER_X[s]
        hk = f"{W}|EQ|HDR-{s}"
        y_ahu = 34.03 if fam == "CHW" else 35.735
        plant_y = {"CHWF": 30.4, "CHWR": 31.2, "HWF": 37.0, "HWR": 36.4}[s]
        mains = {qd: dn_for(g, f"{qd}|{s}|MAIN", 0, sum(floor_q(g, qd, i, s) for i in g.site.occ), fam)
                 for qd in QUADS if WING[qd] == W}
        q_ahu = ahu["q_chw_ls"] if fam == "CHW" else ahu["q_lthw_ls"]
        dn_ahu = dn_for(g, f"{W}|{s}|AHU", 0, q_ahu, fam)
        q_tot = g.plant_q[W][fam]
        dn_h = 200
        ports = [mkport("MAIN-S" + W, P(x, HEADER_Y[0], Z_ROOF), D(0, -1, 0), mains["S" + W], s),
                 mkport("MAIN-N" + W, P(x, HEADER_Y[1], Z_ROOF), D(0, 1, 0), mains["N" + W], s),
                 mkport("AHU", P(x, y_ahu, Z_ROOF + 0.20), D(0, 0, 1), dn_ahu, s)]
        dn_pl = dn_for(g, f"{W}|{s}|PRI", 0, q_tot, fam)
        if s == "CHWR":
            ports.append(mkport("PLANT", P(x - 0.26, plant_y, Z_ROOF), D(-1, 0, 0), dn_pl, s))
        else:
            ports.append(mkport("PLANT", P(x, plant_y, Z_ROOF + 0.20), D(0, 0, 1), dn_pl, s))
        a, b = P(x, HEADER_Y[0] + 0.30, Z_ROOF), P(x, HEADER_Y[1] - 0.30, Z_ROOF)

        def hb(geo, a=a, b=b, ports=ports, fam=fam, x=x):
            draw_header(geo, a, b, dn_h, fam, [(Vector(p["point"]) - Vector(p["dir"]) * 0.20, Vector(p["point"]), p["dn"])
                                               for p in ports[2:]])
            for p in ports[:2]:
                pp, dd = Vector(p["point"]), Vector(p["dir"])
                geo.cone(pp - dd * 0.30, pp, r_out(fam, dn_h, True), r_out(fam, p["dn"], True), mat=1)
        parent = g.runs[f"{W}|{s}|PRI"]["last_key"]
        add_equipment(g, hk, "Distribution Header (Manifold)", s, W, f"{W}-{fam}-PLANT", hb,
                      f"DN{dn_h} x {HEADER_Y[1] - HEADER_Y[0]:.1f} m",
                      {"tag": f"HDR-{s}-{W}", "dn": dn_h, "design_flow_ls": round(q_tot, 3),
                       "velocity_ms": round(hydraulics(q_tot, dn_h, fam)[0], 3), "circuits": 3,
                       "fittings": "automatic air vent (top), drain valve (bottom)"},
                      ports, parent=parent, flow=q_tot, sym="HEADER",
                      path=[tuple(P(x, HEADER_Y[0], Z_ROOF)), tuple(P(x, HEADER_Y[1], Z_ROOF))])
        g.headers[(W, s)] = hk
    # --- expansion vessels (on the pump suction / system return)
    for circ, run, pos, d, r, h in (("CHG", f"{W}|CHGR|PRI", (4.50, 28.40), (0, 1), 0.25, 0.90),
                                   ("PHW", f"{W}|PHWR|PRI", (4.50, 38.80), (0, -1), 0.25, 0.90),
                                   ("CHW", f"{W}|CHWR|PRI", (5.85, 29.62), (-1, 0), 0.30, 0.90),
                                   ("LTHW", f"{W}|HWR|PRI", (5.85, 37.70), (-1, 0), 0.30, 0.90)):
        tap = g.taps[(run, "TEV")]
        s_r = g.runs[run]["sys"]
        cpt = P(pos[0] + d[0] * r, pos[1] + d[1] * r, 24.85)
        bk = f"{W}|{s_r}|EV"
        g.run(bk, s_r, [(tap["point"], "S"), (cpt, "E")], 0.0, tap["key"], W, f"{W}-{circ}-PLANT", "PLANT",
              (), outdoor=True, level="RF", coll="PLANT", dn_fix=tap["dn"], group=bk, end_port=(f"{W}|EQ|EV-{circ}", "CONN"))
        ek = f"{W}|EQ|EV-{circ}"
        c0 = P(pos[0], pos[1], 24.15)
        sysv = {"CHG": "CHGR", "PHW": "PHWR", "CHW": "CHWR", "LTHW": "HWR"}[circ]
        vol = round(math.pi * r * r * h * 1000 * 0.85)
        add_equipment(g, ek, "Expansion Vessel", sysv, W, f"{W}-{circ}-PLANT",
                      (lambda geo, c0=c0, r=r, h=h: draw_vessel(geo, c0, r, h, 0)), f"{vol} L",
                      {"tag": f"EV-{circ}-{W}", "nominal_volume_L": vol, "type": "diaphragm, pre-charged",
                       "note": "volume indicative - to be calculated from system water content"},
                      [mkport("CONN", cpt, D(-d[0], -d[1], 0), tap["dn"], sysv)], parent=g.runs[bk]["last_key"],
                      sym="EXP_VESSEL", path=[tuple(c0), tuple(c0 + Vector((0, 0, h)))])


# ----------------------------------------------------------------------------- AHU coil connections
def build_ahu(g, wing):
    P, D = mirror_fn("S" + wing)
    ahu = g.loads["ahu"][wing]
    obj = ahu_object(wing)
    BF, STR, FLX, PICV = ("Isolation Valve (Butterfly)", "Strainer", "Flexible Connector", "Control Valve (2-Port PICV)")
    for fam, y, s_f, s_r, side in (("CHW", 34.03, "CHWF", "CHWR", -1), ("LTHW", 35.735, "HWF", "HWR", 1)):
        q = ahu["q_chw_ls"] if fam == "CHW" else ahu["q_lthw_ls"]
        for s in (s_f, s_r):
            F = s == s_f
            key = f"{wing}|{s}|AHU"
            hk = g.headers[(wing, s)]
            x = HEADER_X[s]
            zr, xd, ze, xe = (25.40, 16.2, 24.80, 17.999) if F else (25.82, 16.8, 25.20, 17.999)
            loc_pts = [(x, y, Z_ROOF + 0.20), (x, y, zr), (xd, y, zr), (xd, y, ze), (xe, y, ze)]
            w_side = tuple(D(0, side, 0))
            if F:
                fl = [("ISO1", BF, (9.6, y, zr), w_side), ("STR1", STR, (16.75, y, ze), w_side),
                      ("ISO2", BF, (17.20, y, ze), w_side), ("FLEX", FLX, (17.55, y, ze), None)]
            else:
                fl = [("ISO1", BF, (9.2, y, zr), None), ("ISO2", BF, (17.08, y, ze), w_side),
                      ("PICV", PICV, (17.38, y, ze), None), ("FLEX", FLX, (17.78, y, ze), None)]
            feats = []
            for nm, typ, at, w in fl:
                f = {"kind": "valve", "typ": typ, "at": tuple(P(*at)), "name": nm}
                if w:
                    f["w"] = w
                feats.append(f)
            feats += [dict(x_) for x_ in g.d.aav.get(key, [])]
            pts = [(P(*p), f"V{j}") for j, p in enumerate(loc_pts)]
            rec = g.run(key, s, pts, q, hk, wing, f"{wing}-{fam}-AHU", "PLANT", feats, outdoor=True, level="RF",
                        coll="PLANT", group=key, end_port=("HVAC:" + str(obj), f"{fam} coil {'flow' if F else 'return'}"))
            g.connections.append({"run": key, "end": "start", "equipment": hk, "port": "AHU",
                                  "point": tuple(pts[0][0]), "element": rec["keys"][0]})
            for k in rec["keys"][-2:]:
                g.by_key[k].extra["touch_obj"] = obj


# ----------------------------------------------------------------------------- roof mains and risers
def riser_outdoor(P):
    """Outdoor = above the roof and outside the MS riser upstand (plan)."""
    a, b = P(12.6, 0.6), P(14.6, 3.0)
    x0, x1, y0, y1 = min(a.x, b.x), max(a.x, b.x), min(a.y, b.y), max(a.y, b.y)

    def f(p):
        return p.z > Z_ROOF - 0.5 and not (x0 <= p.x <= x1 and y0 <= p.y <= y1)
    return f


def build_main(g, q):
    site = g.site
    P, D = mirror_fn(q)
    W = WING[q]
    order = ("CHWR", "CHWF", "HWR", "HWF")
    q0 = {s: sum(floor_q(g, q, i, s) for i in site.occ) for s in LANES}
    dn0 = {s: dn_for(g, f"{q}|{s}|MAIN", 0, q0[s], fam_of(s)) for s in LANES}
    o2, W2 = lane_offsets(dn0, ROOF_GAP, True, order)
    z_bot = site.lv(site.occ[0])["zA"] - 0.45
    od = riser_outdoor(P)
    info = {"o2": o2, "W2": W2, "dn0": dn0, "runs": []}
    for s in LANES:
        fam = fam_of(s)
        key = f"{q}|{s}|MAIN"
        y2 = Y_RS + o2[s]
        loc_pts = [(HEADER_X[s], HEADER_Y[0], Z_ROOF), (HEADER_X[s], y2, Z_ROOF), (RISER_X[s], y2, Z_ROOF),
                   (RISER_X[s], RISER_Y, Z_ROOF), (RISER_X[s], RISER_Y, z_bot)]
        feats = []
        for i in reversed(site.occ):
            lv = site.lv(i)
            fq = floor_q(g, q, i, s)
            feats.append({"kind": "tap", "at": tuple(P(RISER_X[s], RISER_Y, lv["zA"])), "dir": tuple(D(0, -1, 0)),
                          "q": fq, "name": "T" + lv["code"], "dn_b": dn_for(g, f"{q}|{lv['code']}|E|{s}", 0, fq, fam)})
        iso = "Isolation Valve (Ball)" if dn0[s] <= 50 else "Isolation Valve (Butterfly)"
        feats.append({"kind": "valve", "typ": iso, "at": tuple(P(HEADER_X[s], 28.9, Z_ROOF)), "name": "ISO1"})
        if SYSTEMS[s][2] == "R":
            feats.append({"kind": "valve", "typ": "Balancing Valve (DRV)", "at": tuple(P(HEADER_X[s], 28.25, Z_ROOF)),
                          "name": "DRV1", "extra": {"function": "riser commissioning set"}})
        feats.append({"kind": "valve", "typ": "Drain Valve", "at": tuple(P(RISER_X[s], RISER_Y, z_bot + 0.15)),
                      "name": "DRN1", "w": tuple(D(0, -1, 0))})
        feats += [dict(x) for x in g.d.aav.get(key, [])]
        hk = g.headers[(W, s)]
        pts = [(P(*p), f"V{j}") for j, p in enumerate(loc_pts)]
        rec = g.run(key, s, pts, q0[s], hk, W, f"{q}-{fam}-MAIN", "RISER", feats, end="cap", outdoor=od, group=key)
        g.connections.append({"run": key, "end": "start", "equipment": hk, "port": "MAIN-" + q,
                              "point": tuple(pts[0][0]), "element": rec["keys"][0]})
        info["runs"].append(key)
    g.bundle_info[(q, "MAIN")] = info


# ----------------------------------------------------------------------------- floors
def lane_pts(plan, z, hops, Vc, o, zh):
    pts = []
    for k in range(len(plan) - 1):
        pts.append((plan[k].x, plan[k].y, z))
        seg = Seg(Vc[k], Vc[k + 1])
        for hk_, a0, a1 in sorted([h for h in hops if h[0] == k], key=lambda h: h[1]):
            p0, p1 = seg.pt(a0, o), seg.pt(a1, o)
            pts += [(p0.x, p0.y, z), (p0.x, p0.y, zh), (p1.x, p1.y, zh), (p1.x, p1.y, z)]
    pts.append((plan[-1].x, plan[-1].y, z))
    out, last = [], None
    for p in pts:                       # drop duplicates
        if last is None or (Vector(p) - Vector(last)).length > 1e-6:
            out.append(p)
        last = p
    return out


def fcu_rods(g, c, t, n, L, top_z):
    rods = []
    for sa in (-1, 1):
        for sb in (-1, 1):
            p = c + t * (sa * (L / 2 - 0.08)) + n * (sb * (FCU_W / 2 - 0.03))
            zt = g.soffit(p.x, p.y, top_z + 0.01)
            rods.append((Vector((p.x, p.y, top_z - 0.05)), Vector((p.x, p.y, zt))))
    return rods


def build_floor(g, q, i):
    site = g.site
    lv = site.lv(i)
    code = lv["code"]
    P, D = mirror_fn(q)
    W = WING[q]
    zA, zB, zst, zH = lv["zA"], lv["zB"], lv["zstub"], lv["zH"]
    kE = {s: f"{q}|{code}|E|{s}" for s in LANES}
    kW = {s: f"{q}|{code}|W|{s}" for s in LANES}
    kS = {s: f"{q}|{code}|SP|{s}" for s in LANES}
    qE = {s: bundle_q(g, q, i, "E", s) for s in LANES}
    qW = {s: bundle_q(g, q, i, "W", s) for s in LANES}
    qS = {s: bundle_q(g, q, i, "SP", s) for s in LANES}
    dnE = {s: dn_for(g, kE[s], 1, qE[s], fam_of(s)) for s in LANES}
    dnW = {s: dn_for(g, kW[s], 0, qW[s], fam_of(s)) for s in LANES}
    dnS = {s: dn_for(g, kS[s], 0, qS[s], fam_of(s)) for s in LANES}
    oE, WE = lane_offsets(dnE, BUNDLE_GAP)
    oW, WW = lane_offsets(dnW, BUNDLE_GAP)
    y_Ww = 7.5 + 0.035 + WW / 2
    x_Ws = WEST_STRIP + WW / 2
    y_sp = y_Ww + WW / 2 + 0.12
    xr0 = max(RISER_X.values()) + 0.25
    V = {"E": [Vector((xr0, Y_S)), Vector((X_E, Y_S)), Vector((X_E, Y_L)), Vector((40.0, Y_L))],
         "W": [Vector((xr0, Y_S)), Vector((X_WN, Y_S)), Vector((X_WN, y_Ww)), Vector((x_Ws, y_Ww)), Vector((x_Ws, 40.0))],
         "SP": [Vector((x_Ws, y_sp)), Vector((x_Ws, Y_SS)), Vector((20.0, Y_SS))]}
    fac = {"E1": -1, "E2": -1, "E3": -1, "L1": -1, "W2": 1, "W3": 1, "W4": 1, "W1": -1, "S1": -1}
    F = {}
    for name, b, k, c, o, w in FCU_DEF:
        ld = g.loads["fcu"][(q, i, name)]
        fk = f"{q}|{code}|FCU-{name}"
        seg = Seg(V[b][k], V[b][k + 1])
        a_c = seg.along(c)
        sh = g.d.fcu_shift.get(fk, 0.0)
        a_f0 = a_c + FCU_LEAD + sh
        F[name] = {"b": b, "k": k, "a_t": a_f0 - (FCU_LEAD - FCU_TAP), "a_f0": a_f0, "L": ld["length_m"],
                   "key": fk, "fac": fac[name], "ld": ld}
    for b in V:                                   # bundle ends at the last FCU tap
        last = BUNDLE_FCUS[b][-1]
        f = F[last]
        seg = Seg(V[b][f["k"]], V[b][f["k"] + 1])
        V[b][-1] = seg.pt(f["a_t"])
    off = {"E": oE, "W": oW, "SP": {s: -oW[s] for s in LANES}}
    tier = {"E": zA, "W": zB, "SP": zA}
    rod_half = max(WE, WW) / 2 + ROD_MARGIN
    for b in V:
        g.bundle_info[(q, code, b)] = {"V": [v.copy() for v in V[b]], "o": off[b], "z": tier[b], "zH": zH,
                                       "W": WE if b == "E" else WW, "rod_half": rod_half,
                                       "hops": list(g.d.hops.get(f"{q}|{code}|{b}", [])),
                                       "fcus": [(F[n]["k"], F[n]["a_f0"], F[n]["a_f0"] + F[n]["L"]) for n in BUNDLE_FCUS[b]],
                                       "runs": [], "P": P, "D": D, "level": code, "quad": q, "wing": W}
    main_taps = {s: g.taps[(f"{q}|{s}|MAIN", "T" + code)] for s in LANES}

    def valve_feats(b, s, o, z):
        k, d = FLOOR_VALVES[b]
        seg = Seg(V[b][k], V[b][k + 1])
        out = []
        for j, (typ, coord) in enumerate(d[s]):
            p = seg.pt(seg.along(coord), o)
            out.append({"kind": "valve", "typ": typ, "at": tuple(P(p.x, p.y, z)), "name": f"{b}V{j + 1}"})
        return out

    def fcu_taps(b, s, o, z, kb):
        out = []
        for n in BUNDLE_FCUS[b][:-1]:
            f = F[n]
            seg = Seg(V[b][f["k"]], V[b][f["k"] + 1])
            p = seg.pt(f["a_t"], o)
            qf = fcu_q(g, q, i, n, s)
            out.append({"kind": "tap", "at": tuple(P(p.x, p.y, z)), "dir": (0, 0, 1), "q": qf, "name": "T" + n,
                        "dn_b": dn_for(g, f"{q}|{code}|FCU-{n}|{s}", 0, qf, fam_of(s))})
        return out

    def hops_of(b):
        return [h for h in g.bundle_info[(q, code, b)]["hops"]]

    net = {s: f"{q}-{fam_of(s)}-{code}" for s in LANES}
    # E bundle (tier A) - carries the W bundle flow until the tee-up in the south strip
    for s in LANES:
        o = oE[s]
        plan = [Vector((RISER_X[s], Y_S + o))] + offset_pts(V["E"], o)[1:]
        loc = lane_pts(plan, zA, hops_of("E"), V["E"], o, zH)
        pts = [(main_taps[s]["point"], "S")] + [(P(*p), f"V{j}") for j, p in enumerate(loc)]
        feats = fcu_taps("E", s, o, zA, "E") + valve_feats("E", s, o, zA)
        feats.append({"kind": "tap", "at": tuple(P(RISER_X[s], Y_TW, zA)), "dir": (0, 0, 1), "q": qW[s], "name": "TW",
                      "dn_b": dnW[s]})
        feats += [dict(x) for x in g.d.aav.get(kE[s], [])]
        g.run(kE[s], s, pts, qE[s] + qW[s], main_taps[s]["key"], W, net[s], "FLOOR", feats,
              end=("turn", (0, 0, 1), "TL1"), level=code, group=kE[s])
        g.bundle_info[(q, code, "E")]["runs"].append(kE[s])
    # W bundle (tier B)
    for s in LANES:
        o = oW[s]
        tw = g.taps[(kE[s], "TW")]
        plan = [Vector((RISER_X[s], Y_S + o))] + offset_pts(V["W"], o)[1:]
        loc = lane_pts(plan, zB, hops_of("W"), V["W"], o, zH)
        pts = [(tw["point"], "S"), (P(RISER_X[s], Y_TW, zB), "R")] + [(P(*p), f"V{j}") for j, p in enumerate(loc)]
        seg3 = Seg(V["W"][3], V["W"][4])
        psp = seg3.pt(seg3.along(y_sp), o)
        feats = fcu_taps("W", s, o, zB, "W") + valve_feats("W", s, o, zB)
        feats.append({"kind": "tap", "at": tuple(P(psp.x, psp.y, zB)), "dir": (0, 0, -1), "q": qS[s], "name": "TSP",
                      "dn_b": dnS[s]})
        feats += [dict(x) for x in g.d.aav.get(kW[s], [])]
        g.run(kW[s], s, pts, qW[s], tw["key"], W, net[s], "FLOOR", feats, end=("turn", (0, 0, 1), "TW4"),
              level=code, group=kW[s])
        g.bundle_info[(q, code, "W")]["runs"].append(kW[s])
    # spur (tier A) - west-facade bay W1 and south-facade bay S1
    for s in LANES:
        o = -oW[s]
        ts = g.taps[(kW[s], "TSP")]
        plan = offset_pts(V["SP"], o)
        loc = lane_pts(plan, zA, hops_of("SP"), V["SP"], o, zH)
        pts = [(ts["point"], "S")] + [(P(*p), f"V{j}") for j, p in enumerate(loc)]
        feats = fcu_taps("SP", s, o, zA, "SP") + valve_feats("SP", s, o, zA)
        feats += [dict(x) for x in g.d.aav.get(kS[s], [])]
        g.run(kS[s], s, pts, qS[s], ts["key"], W, net[s], "FLOOR", feats, end=("turn", (0, 0, 1), "TS1"),
              level=code, group=kS[s])
        g.bundle_info[(q, code, "SP")]["runs"].append(kS[s])
    # fan coil units and their branches
    lane_key = {"E": kE, "W": kW, "SP": kS}
    for name, b, k, c, o_, w in FCU_DEF:
        f = F[name]
        seg = Seg(V[b][k], V[b][k + 1])
        t, n = D(seg.t.x, seg.t.y, 0), D(seg.n.x, seg.n.y, 0)
        ports, last_keys = [], {}
        for s in LANES:
            o = off[b][s]
            tap = g.taps[(lane_key[b][s], "T" + name)]
            B0 = tap["point"]
            B1 = Vector((B0.x, B0.y, zst))
            pf = seg.pt(f["a_f0"], o)
            B2 = P(pf.x, pf.y, zst)
            bk = f"{q}|{code}|FCU-{name}|{s}"
            qf = fcu_q(g, q, i, name, s)
            hl = (B2 - B1).length
            if SYSTEMS[s][2] == "F":
                vf = [{"kind": "valve", "typ": "Isolation Valve (Ball)", "at": tuple(B1 + t * (hl * 0.62)), "name": "ISO"}]
            else:
                vf = [{"kind": "valve", "typ": "Control Valve (2-Port PICV)", "at": tuple(B1 + t * (hl * 0.42)),
                       "name": "PICV"},
                      {"kind": "valve", "typ": "Isolation Valve (Ball)", "at": tuple(B1 + t * (hl * 0.80)), "name": "ISO"}]
            rec = g.run(bk, s, [(B0, "S"), (B1, "C"), (B2, "E")], qf, tap["key"], W, net[s], "FLOOR", vf,
                        level=code, group=bk, end_port=(f["key"], s), coll=(code, "HTG" if is_heating(s) else "CHW"))
            last_keys[s] = rec["last_key"]
            ports.append(mkport(s, B2, -t, rec["dns"][-1], s))
        pc = seg.pt(f["a_f0"] + f["L"] / 2, 0)
        c3 = P(pc.x, pc.y, lv["zf0"] + FCU_H / 2)
        rods = fcu_rods(g, c3, t, n, f["L"], lv["zf0"] + FCU_H)
        room = -f["fac"]
        ld = f["ld"]

        pl_off = max(FCU_W / 2 - 0.05, (WE if b == "E" else WW) / 2 + 0.035)

        def bld(geo, c3=c3, t=t, n=n, L=f["L"], room=room, rods=rods, pl_off=pl_off):
            draw_fcu(geo, c3, t, n, UP, L, room, lv["ceil"], lv["zf0"], pl_off)
            for r0, r1 in rods:
                geo.cyl(r0, r1 - Vector((0, 0, geo.cut)), 0.005, seg=6, mat=4)
        add_equipment(g, f["key"], "Fan Coil Unit (4-pipe, concealed ceiling)", "HEQ", W, f"{q}-FCU-{code}", bld,
                      ld["model"], dict(ld, tag=f"FCU-{q}-{code}-{name}", facade_bay=name,
                                        coil_dp_kPa=BASIS["terminal_pressure_drops_kPa"]["fan_coil_coil"]),
                      ports, parent=last_keys["CHWF"], level=code, coll=(code, "FCU"), loc="FLOOR",
                      mats=["EQ_FCU", "EQ_DARK", "EQ_GRILLE", "EQ_FAN", "STEEL"], sym="FCU",
                      flow=ld["q_chw_ls"], path=[tuple(c3 - t * (f["L"] / 2)), tuple(c3 + t * (f["L"] / 2))],
                      excl={f"{q}|{code}|FCU-{name}|{s}" for s in LANES})
        g.fcus.append(f["key"])


# =============================================================================
# 11. SUPPORTS, RESERVED ZONES, PROPOSED BUILDER'S WORK
# =============================================================================
SUP_REV0 = 3.0          # first-pass uniform support spacing (REV0)


def place_positions(lo, hi, spacing, forbid, uniform_from=None):
    """Support positions on [lo, hi]: evenly spread at <= spacing; positions in a
    forbidden interval are pushed to its nearest edge."""
    if hi - lo < 0.05:
        return []
    if uniform_from is not None:
        a, out = uniform_from, []
        while a <= hi:
            if a >= lo:
                out.append(a)
            a += spacing
    else:
        nint = max(1, math.ceil((hi - lo) / spacing - 1e-9))
        out = [lo + j * (hi - lo) / nint for j in range(nint + 1)]
    res = []
    for a in out:
        for f0, f1 in sorted(forbid):
            if f0 < a < f1:
                c0, c1 = f0, f1
                a = c0 if (a - c0 <= c1 - a and c0 >= lo) or c1 > hi else c1
        if lo - 1e-6 <= a <= hi + 1e-6 and all(abs(a - r) > 0.25 for r in res):
            res.append(a)
    return sorted(res)


def place_greedy(lo, hi, spacing, forbid, min_gap=0.25, max_span=None):
    """Code-rule placement: walk from lo to hi keeping every span <= spacing wherever the
    forbidden intervals allow; a forbidden stretch longer than the spacing forces a longer
    span (reported by rule H7 - never hidden)."""
    if hi - lo < 0.05:
        return []
    F = []
    for f0, f1 in sorted(forbid):
        if F and f0 <= F[-1][1]:
            F[-1][1] = max(F[-1][1], f1)
        else:
            F.append([f0, f1])

    def blocked(a):
        return next((f for f in F if f[0] < a < f[1]), None)
    a = lo
    f = blocked(a)
    if f:
        a = f[1]
    if a > hi + 1e-6:
        return []
    res = [a]
    max_span = max_span or spacing / 0.85
    while res[-1] < hi - 1e-6:
        prev = res[-1]
        cand = min(prev + spacing, hi)
        f = blocked(cand)
        if f:
            if f[0] - prev <= min_gap and len(res) >= 2 and f[0] - res[-2] <= max_span and f[0] > prev + 1e-6:
                res[-1] = prev = f[0]                     # move the last support up to the forbidden stretch
            if f[0] - prev > min_gap:
                cand = f[0]
            elif f[1] <= hi + 1e-6:
                cand = f[1]
            else:
                break
        if cand <= prev + 1e-6:
            break
        res.append(cand)
    return res


def trapeze(geo, c, t, n, half, z_lane, r_max, lanes, z_top_fn):
    """Trapeze hanger: 41x41 channel under the lanes, two M10 rods to the soffit, saddles."""
    zc = z_lane - r_max - 0.005 - 0.0205
    geo.obox(Vector((c.x, c.y, zc)), n, t, half + 0.035, 0.0205, 0.0205, mat=0)
    for sgn in (-1, 1):
        p = c + n * (sgn * half)
        zt = z_top_fn(p) - geo.cut
        geo.cyl(Vector((p.x, p.y, zc - 0.03)), Vector((p.x, p.y, zt)), 0.005, seg=6, mat=0)
        geo.cyl(Vector((p.x, p.y, zc - 0.035)), Vector((p.x, p.y, zc - 0.02)), 0.009, seg=6, mat=1)
    for po, rl in lanes:
        q = c + n * po
        geo.obox(Vector((q.x, q.y, z_lane - rl - 0.0025)), t, n, 0.05, rl * 0.7, 0.0025, mat=1)


def stand(geo, c, t, n, half, z_lane, r_max, base_z=24.0):
    """Roof pipe stand: two posts on base plates, cross member under the pipes."""
    base_z += geo.cut
    zc = z_lane - r_max - 0.005 - 0.0205
    geo.obox(Vector((c.x, c.y, zc)), n, t, half + 0.04, 0.0205, 0.0205, mat=0)
    for sgn in (-1, 1):
        p = c + n * (sgn * half)
        geo.obox(Vector((p.x, p.y, (base_z + zc - 0.0205) / 2)), n, t, 0.0205, 0.0205, (zc - 0.0205 - base_z) / 2, mat=0)
        geo.obox(Vector((p.x, p.y, base_z + 0.006)), n, t, 0.09, 0.09, 0.006, mat=1)  # base plate


def post_stand(geo, c, t, n, side, z_lane, r, base_z=24.0):
    """Single-post roof stand with a short arm (posts of stacked pipes on opposite sides)."""
    base_z += geo.cut
    off = side * (r + 0.08)
    p = c + n * off
    za = z_lane - r - 0.005 - 0.0205
    geo.obox(Vector((p.x, p.y, (base_z + za + 0.0205) / 2)), n, t, 0.0205, 0.0205, (za + 0.0205 - base_z) / 2, mat=0)
    m = c + n * (off / 2 - side * r * 0.25)
    geo.obox(Vector((m.x, m.y, za)), n, t, abs(off) / 2 + r * 0.25 + 0.02, 0.0205, 0.0205, mat=0)
    geo.obox(Vector((p.x, p.y, base_z + 0.006)), n, t, 0.08, 0.08, 0.006, mat=1)


def clevis_set(geo, c, t, n, z_lane, lanes, z_top_fn):
    """Individual clevis hangers: one M10 rod per pipe from the soffit to a clevis band
    around the insulation (used where a trapeze channel does not fit)."""
    for po, rl in lanes:
        q = c + n * po
        p = Vector((q.x, q.y, z_lane))
        geo.cyl(p - t * 0.016, p + t * 0.016, rl + 0.004, seg=12, mat=1)
        top = z_top_fn(p) - geo.cut
        geo.cyl(Vector((p.x, p.y, z_lane + rl + 0.004)), Vector((p.x, p.y, top)), 0.005, seg=6, mat=1)


def add_support(g, key, typ, level, wing, coll, build, excl, path, extra, loc):
    g.add(key=key, cls="Pipe Support", typ=typ, sym="HANGER", sys="HSUP", level=level, wing=wing,
          net=extra.get("bundle", key), dn=None, flow=0.0, length=0.0, parent=None, path=path, build=build,
          mats=["SUP_STEEL", "SUP_DARK"], coll=coll, size=extra.get("size", ""), extra=extra, fam="-", loc=loc,
          group=key, excl=set(excl))
    g.supports.append(key)


def wall_bracket(geo, c, t, n, wo, far, z_lane, r_max, lanes):
    """Cantilever 41x41 wall bracket: wall plate on the wall face at lateral offset wo
    (signed along n), arm under the lanes to lateral offset far, pipe saddles."""
    sg = 1.0 if wo > 0 else -1.0
    zc = z_lane - r_max - 0.005 - 0.0205
    w0 = wo - sg * geo.cut
    p = c + n * (w0 - sg * 0.004)
    geo.obox(Vector((p.x, p.y, zc + 0.02)), n, t, 0.004, 0.06, 0.08, mat=1)          # wall plate
    a0, a1 = w0 - sg * 0.008, far
    m = c + n * ((a0 + a1) / 2)
    geo.obox(Vector((m.x, m.y, zc)), n, t, abs(a1 - a0) / 2, 0.0205, 0.0205, mat=0)   # arm
    for po, rl in lanes:
        q = c + n * po
        geo.obox(Vector((q.x, q.y, z_lane - rl - 0.0025)), t, n, 0.05, rl * 0.7, 0.0025, mat=1)


WALL_ZONES = {  # bundle segment -> (along-axis coordinate range (local), wall face lateral coordinate, axis)
    ("W", 2): ((9.0, 12.6), 7.5, "y"),
}


def build_floor_supports(g, q, code):
    lvi = next(i for i in g.site.occ if g.site.code(i) == code)
    col_half = g.site.lv(lvi)["col"]
    for b in ("E", "W", "SP"):
        bi = g.bundle_info[(q, code, b)]
        P, D, Vc = bi["P"], bi["D"], bi["V"]
        bkey = f"{q}|{code}|{b}"
        dmin = min(min(g.runs[k]["dns"]) for k in bi["runs"])
        rmax = max(r_out(fam_of(g.runs[k]["sys"]), max(g.runs[k]["dns"]), False) for k in bi["runs"])
        spacing = SUP_REV0 if g.d.sup_rule == "rev0" else support_spacing(dmin)
        cum = 0.0
        positions, seginfo = [], []
        for k in range(len(Vc) - 1):
            seg = Seg(Vc[k], Vc[k + 1])
            R0 = max(elbow_r(fam_of(g.runs[k_]["sys"]), max(g.runs[k_]["dns"]), False) for k_ in bi["runs"])
            lo = (max(RISER_X.values()) + R0 + 0.06 - Vc[0].x) if (k == 0 and b in ("E", "W")) else \
                (0.15 if k == 0 else 0.30 + rmax)
            hi = seg.L - (0.30 + rmax)
            hard_c = [(a0 - 0.06, a1 + 0.06) for kk, a0, a1 in bi["fcus"] if kk == k]      # no hanger of any kind
            for kk, a0, a1 in bi["hops"]:
                if kk == k:
                    hard_c.append((a0 - 0.18, a1 + 0.18))
            forbid = []                                                           # trapeze only
            c0, c1 = sorted((seg.coord(0), seg.coord(seg.L)))
            gl = math.ceil(c0 / g.site.bay - 1e-9)
            lat = seg.a.y if seg.axis == "x" else seg.a.x           # lateral coordinate of the strip
            d_col = abs(lat - round(lat / g.site.bay) * g.site.bay)  # to the nearest parallel grid line
            half_tr = (bi["rod_half"] if k == 0 and b in ("E", "W") else bi["W"] / 2 + ROD_MARGIN) + 0.035
            while gl * g.site.bay <= c1 + 1e-9:                       # columns and beam lines
                ag = seg.along(gl * g.site.bay)
                if d_col < half_tr + col_half + 0.06:                  # column beside the strip
                    forbid.append((ag - col_half - 0.12, ag + col_half + 0.12))
                else:                                                  # beam overhead: rods on the beam or clear of it
                    bh = BEAM_W / 2
                    hard_c += [(ag - bh - 0.04, ag - bh + 0.012), (ag + bh - 0.012, ag + bh + 0.04)]
                gl += 1
            hard = hard_c + g.d.sup_forbid_hard.get(f"{bkey}|{k}", [])
            soft = g.d.sup_forbid.get(f"{bkey}|{k}", [])
            if g.d.sup_rule == "rev0":
                start = (1.5 - cum) % SUP_REV0
                pos = place_positions(lo, hi, SUP_REV0, forbid + hard + soft, uniform_from=start)
            else:
                pos = place_greedy(lo, hi, spacing * 0.85, forbid + hard + soft)
            for a in pos:
                positions.append((k, a, "std"))
            seginfo.append((k, cum, lo, hi, hard, not (k == 0 and b == "E")))
            cum += seg.L
        if g.d.sup_rule != "rev0":                 # forced long spans: clevis hangers where a trapeze cannot go
            lim = support_spacing(dmin) - 0.20      # outer lanes are longer than the centre line at corners
            S = sorted(seginfo[k_][1] + a_ for k_, a_, _ in positions)

            def allowed(x):
                for k_, c_, lo_, hi_, hard_, ok_ in seginfo:
                    if ok_ and c_ + lo_ - 1e-6 <= x <= c_ + hi_ + 1e-6 and \
                            not any(f0 < x - c_ < f1 for f0, f1 in hard_):
                        return k_, x - c_
                return None
            for s0, s1 in zip(S, S[1:]):
                sc = s0
                while s1 - sc > lim:
                    x0 = min(sc + spacing * 0.85, s1 - 0.25)
                    cands = [x0 - 0.02 * j for j in range(int((x0 - sc - 0.25) / 0.02) + 1)]
                    reach = min(sc + support_spacing(dmin) - 0.02, s1 - 0.25)
                    cands += [x0 + 0.02 * j for j in range(1, int((reach - x0) / 0.02) + 1)]
                    x, found = None, None
                    for x in cands:
                        found = allowed(x)
                        if found:
                            break
                    if not found:
                        break
                    positions.append((found[0], found[1], "clevis"))
                    sc = x
        positions.sort(key=lambda x: (x[0], x[1]))
        nxt, numbered = defaultdict(int), []
        for k_, a_, kd in positions:                          # (segment, index in segment, along, kind)
            numbered.append((k_, nxt[k_], a_, kd))
            nxt[k_] += 1
        positions = numbered
        if b == "E" and g.d.sup_rule != "rev0":                   # riser exit: two-tier trapeze (E + W)
            biW = g.bundle_info[(q, code, "W")]
            xs = [RISER_X[s_] for s_ in LANES]
            rA = {s_: r_out(fam_of(s_), g.runs[f"{bkey}|{s_}"]["dns"][0], False) for s_ in LANES}
            rB = {s_: r_out(fam_of(s_), g.runs[f"{q}|{code}|W|{s_}"]["dns"][0], False) for s_ in LANES}
            rr = max(list(rA.values()) + list(rB.values()))
            cx = (min(xs) + max(xs)) / 2
            half = (max(xs) - min(xs)) / 2 + rr + 0.035
            c = P(cx, Y_EXIT, bi["z"])
            cB = P(cx, Y_EXIT, biW["z"])
            t, n = D(0, -1, 0), D(1, 0, 0)
            lanesA = [(RISER_X[s_] - cx, rA[s_]) for s_ in LANES]
            lanesB = [(RISER_X[s_] - cx, rB[s_]) for s_ in LANES]
            key = f"{bkey}|SUP|X|0"

            def zt0(p, z=bi["z"]):
                return g.soffit(p.x, p.y, z + 0.05)

            def bld_x(geo, c=c, t=t, n=n, half=half, zA_=bi["z"], zB_=biW["z"], lanesA=lanesA, lanesB=lanesB,
                      rA_=max(rA.values()), rB_=max(rB.values()), zt=zt0):
                trapeze(geo, c, t, n, half, zA_, rA_, lanesA, zt)
                zc = zB_ - rB_ - 0.005 - 0.0205
                geo.obox(Vector((c.x, c.y, zc)), n, t, half + 0.035, 0.0205, 0.0205, mat=0)
                for po, rl in lanesB:
                    q_ = c + n * po
                    geo.obox(Vector((q_.x, q_.y, zB_ - rl - 0.0025)), t, n, 0.05, rl * 0.7, 0.0025, mat=1)
            add_support(g, key, "Trapeze Hanger, two-tier (2 x M10 rod, 2 x 41x41 channel)", code, bi["wing"],
                        (code, "SUP"), bld_x, bi["runs"] + biW["runs"], [tuple(c - n * half), tuple(c + n * half)],
                        {"bundle": bkey, "segment": -1, "index": 0, "along_m": 0.0, "spacing_rule": g.d.sup_rule,
                         "max_spacing_m": spacing, "size": "M10 / 2 x 41x41", "role": "riser exit (E and W bundles)"},
                        "FLOOR")
            bi.setdefault("sup_pts", []).append((-1, 0.0, c))
            biW.setdefault("sup_pts", []).append((-1, 0.0, cB))
        for k, j, a, kind in positions:
            seg = Seg(Vc[k], Vc[k + 1])
            inhop = any(kk == k and a0 < a < a1 for kk, a0, a1 in bi["hops"])
            z = bi["zH"] if inhop else bi["z"]
            cl = seg.pt(a)
            c = P(cl.x, cl.y, z)
            t, n = D(seg.t.x, seg.t.y, 0), D(seg.n.x, seg.n.y, 0)
            lanes = [(bi["o"][g.runs[rk]["sys"]], r_out(fam_of(g.runs[rk]["sys"]), max(g.runs[rk]["dns"]), False))
                     for rk in bi["runs"]]
            half = bi["rod_half"] if k == 0 and b in ("E", "W") else bi["W"] / 2 + ROD_MARGIN
            key = f"{bkey}|SUP|{k}|{j}"
            meta = {"bundle": bkey, "segment": k, "index": j, "along_m": round(a, 3), "spacing_rule": g.d.sup_rule,
                    "max_spacing_m": spacing, "line": f"{bkey}|{k}", "line_o": rnd(P(seg.a.x, seg.a.y).to_2d(), 4),
                    "line_t": rnd(D(seg.t.x, seg.t.y).to_2d(), 4)}
            wz = WALL_ZONES.get((b, k))
            if kind == "clevis":
                def ztc(p, z=z):
                    return g.soffit(p.x, p.y, z + 0.05)
                meta["size"] = "M10 rod + clevis per pipe"
                meta["role"] = "intermediate hanger in a forced long span"
                add_support(g, key, "Clevis Hanger Set (1 x M10 rod per pipe)", code, bi["wing"], (code, "SUP"),
                            (lambda geo, c=c, t=t, n=n, z=z, lanes=lanes, zt=ztc: clevis_set(geo, c, t, n, z, lanes, zt)),
                            bi["runs"], [tuple(c + n * min(o_ for o_, _ in lanes)), tuple(c + n * max(o_ for o_, _ in lanes))],
                            meta, "FLOOR")
            elif wz and wz[0][0] <= seg.coord(a) <= wz[0][1]:
                face = Vector((cl.x, wz[1])) if wz[2] == "y" else Vector((wz[1], cl.y))
                wo = (face - cl).dot(seg.n)
                far = -math.copysign(bi["W"] / 2 + 0.03, wo)
                meta["size"] = "41x41 cantilever on wall"
                add_support(g, key, "Wall Bracket (41x41 cantilever)", code, bi["wing"], (code, "SUP"),
                            (lambda geo, c=c, t=t, n=n, wo=wo, far=far, z=z, rmax=rmax, lanes=lanes:
                             wall_bracket(geo, c, t, n, wo, far, z, rmax, lanes)),
                            bi["runs"], [tuple(c + n * wo), tuple(c + n * far)], meta, "FLOOR")
            else:
                def zt(p, z=z):
                    return g.soffit(p.x, p.y, z + 0.05)
                meta["size"] = "M10 / 41x41"
                add_support(g, key, "Trapeze Hanger (2 x M10 rod, 41x41 channel)", code, bi["wing"], (code, "SUP"),
                            (lambda geo, c=c, t=t, n=n, half=half, z=z, rmax=rmax, lanes=lanes, zt=zt:
                             trapeze(geo, c, t, n, half, z, rmax, lanes, zt)),
                            bi["runs"], [tuple(c - n * half), tuple(c + n * half)], meta, "FLOOR")
            bi.setdefault("sup_pts", []).append((k, a, c))


def parapet_bracket(geo, c, t, n, wo, far, z_lane, r_max, lanes, base_z=24.0):
    """Vertical 41x41 post fixed to the parapet inner face with an arm under the lanes."""
    sg = 1.0 if wo > 0 else -1.0
    zc = z_lane - r_max - 0.005 - 0.0205
    pw = wo - sg * (geo.cut + 0.0205)
    p = c + n * pw
    geo.obox(Vector((p.x, p.y, (base_z + geo.cut + zc + 0.0205) / 2)), n, t, 0.0205, 0.0205,
             (zc + 0.0205 - base_z - geo.cut) / 2, mat=0)
    a0, a1 = pw - sg * 0.0205, far
    m = c + n * ((a0 + a1) / 2)
    geo.obox(Vector((m.x, m.y, zc)), n, t, abs(a1 - a0) / 2, 0.0205, 0.0205, mat=0)
    for po, rl in lanes:
        q = c + n * po
        geo.obox(Vector((q.x, q.y, z_lane - rl - 0.0025)), t, n, 0.05, rl * 0.7, 0.0025, mat=1)


def build_roof_supports(g, q):
    P, D = mirror_fn(q)
    info = g.bundle_info[(q, "MAIN")]
    o2, dn0 = info["o2"], info["dn0"]
    rmax = max(r_out(fam_of(s), dn0[s], True) for s in LANES)
    dmin = min(dn0.values())
    spacing = SUP_REV0 if g.d.sup_rule == "rev0" else support_spacing(dmin)
    y_hi = Y_RS + max(o2.values())
    segs = [  # local centre line of each straight stretch, half width of the stand
        (Vector((8.0, HEADER_Y[0])), Vector((8.0, y_hi)), 0.6 + rmax + 0.06),
        (Vector((HEADER_X["HWF"], Y_RS)), Vector((min(RISER_X.values()), Y_RS)), info["W2"] / 2 + 0.06)]
    info["sup_pts"] = []
    for k, (a, b, half) in enumerate(segs):
        seg = Seg(a, b)
        lo, hi = 0.35 + rmax, seg.L - 0.35 - rmax
        forbid = []
        if k == 0:
            for yv, Lv in ((28.9, 0.3), (28.25, 0.32)):
                av = seg.along(yv)
                forbid.append((av - Lv / 2 - 0.05, av + Lv / 2 + 0.05))
        forbid += g.d.sup_forbid.get(f"{q}|ROOF|{k}", [])
        pos = (place_positions(lo, hi, SUP_REV0, forbid, uniform_from=lo + 0.5) if g.d.sup_rule == "rev0"
               else place_greedy(lo, hi, spacing * 0.85, forbid))
        for j, al in enumerate(pos):
            cl = seg.pt(al)
            c = P(cl.x, cl.y, Z_ROOF)
            t, n = D(seg.t.x, seg.t.y, 0), D(seg.n.x, seg.n.y, 0)
            key = f"{q}|ROOF|SUP|{k}|{j}"
            meta = {"bundle": f"{q}|ROOF", "segment": k, "index": j, "along_m": round(al, 3),
                    "spacing_rule": g.d.sup_rule, "max_spacing_m": spacing, "line": f"{q}|ROOF|{k}",
                    "line_o": rnd(P(seg.a.x, seg.a.y).to_2d(), 4), "line_t": rnd(D(seg.t.x, seg.t.y).to_2d(), 4)}
            if k == 0:
                meta["size"] = "41x41 / base plates"
                add_support(g, key, "Roof Pipe Stand (2 posts, 41x41 channel)", "RF", WING[q], "ROOF_SUP",
                            (lambda geo, c=c, t=t, n=n, half=half: stand(geo, c, t, n, half, Z_ROOF, rmax)),
                            info["runs"], [tuple(c - n * half), tuple(c + n * half)], meta, "ROOF")
            else:
                wo = -0.2 - Y_RS                     # parapet inner face (local y = -0.2)
                far = info["W2"] / 2 + 0.005
                lanes = [(o2[s_], r_out(fam_of(s_), dn0[s_], True)) for s_ in LANES]
                meta["size"] = "41x41 parapet bracket"
                add_support(g, key, "Parapet Bracket (41x41 post and arm)", "RF", WING[q], "ROOF_SUP",
                            (lambda geo, c=c, t=t, n=n, wo=wo, far=far, lanes=lanes:
                             parapet_bracket(geo, c, t, n, wo, far, Z_ROOF, rmax, lanes)),
                            info["runs"], [tuple(c + n * wo), tuple(c + n * far)], meta, "ROOF")
            info["sup_pts"].append((k, al, c))


def build_riser_brackets(g, q):
    P, D = mirror_fn(q)
    site = g.site
    info = g.bundle_info[(q, "MAIN")]
    rmax = max(r_out(fam_of(s), info["dn0"][s], False) for s in LANES)
    lvls = [site.levels[i]["elevation"] for i in site.occ[1:]] + [site.roof]
    codes = [site.code(i) for i in site.occ[1:]] + ["RF"]
    yc = RISER_Y - rmax - 0.03 - 0.0205
    for z0, code in zip(lvls, codes):
        z = z0 + 0.30
        a, b = P(12.82, yc, z), P(max(RISER_X.values()) + 0.15, yc, z)

        def bb(geo, a=a, b=b, z=z):
            a2 = P(12.80 + geo.cut, yc, z)
            geo.box(a2.x, b.x, a.y - 0.0205, a.y + 0.0205, z - 0.0205, z + 0.0205, mat=0)
            for s in LANES:
                p = P(RISER_X[s], (yc + 0.0205 + RISER_Y - r_out(fam_of(s), info["dn0"][s], False)) / 2, z)
                dy = abs((RISER_Y - r_out(fam_of(s), info["dn0"][s], False)) - (yc + 0.0205)) / 2
                geo.box(p.x - 0.03, p.x + 0.03, p.y - dy, p.y + dy, z - 0.02, z + 0.02, mat=1)
        key = f"{q}|{code}|SUP|RISER"
        add_support(g, key, "Riser Bracket (41x41 channel, pipe clamps)", code, WING[q],
                    "ROOF_SUP" if code == "RF" else "RISER_SUP", bb, info["runs"], [tuple(a), tuple(b)],
                    {"bundle": f"{q}|RISER", "size": "41x41 / clamps"}, "RISER")


def build_plant_supports(g, wing):
    """Single-post stands under every horizontal plant / AHU pipe longer than 1 m."""
    keys = [k for k, r in g.runs.items() if k.startswith(wing + "|") and r["loc"] == "PLANT"]
    for rk in keys:
        r = g.runs[rk]
        if rk.endswith("|EV"):
            continue
        V, fam = r["V"], r["fam"]
        side0 = 1 if SYSTEMS[r["sys"]][2] == "R" else -1
        valves = [(nd[0], nd[1]) for nd in r["nodes"] if nd[2] in ("valve", "tee")]
        cum = 0.0
        jn = 0
        for k in range(len(V) - 1):
            a, b = V[k], V[k + 1]
            L = (b - a).length
            if abs(b.z - a.z) > 1e-3 or L < 1.0:
                cum += L
                continue
            dn = max(r["dns"])
            ro = r_out(fam, dn, True)
            R = elbow_r(fam, dn, True)
            lo, hi = R + 0.15, L - R - 0.15
            forbid = [(s0 - cum - 0.06, s1 - cum + 0.06) for s0, s1 in valves if cum - 0.5 < s0 < cum + L + 0.5]
            line = f"{rk}|{k}"
            forbid += g.d.sup_forbid.get(line, [])
            side = g.d.sup_side.get(line, side0)
            spacing = SUP_REV0 if g.d.sup_rule == "rev0" else support_spacing(min(r["dns"]))
            pos = (place_positions(lo, hi, SUP_REV0, forbid, uniform_from=lo + 0.4) if g.d.sup_rule == "rev0"
                   else place_greedy(lo, hi, spacing * 0.85, forbid))
            t = (b - a).normalized()
            n = Vector((-t.y, t.x, 0))
            for al in pos:
                c = a + t * al
                key = f"{rk}|SUP|{k}|{jn}"
                add_support(g, key, "Roof Pipe Stand (single post, arm)", "RF", wing, "ROOF_SUP",
                            (lambda geo, c=c, t=t, n=n, side=side, z=c.z, ro=ro: post_stand(geo, c, t, n, side, z, ro)),
                            [rk], [tuple(c), tuple(c + n * (side * (ro + 0.08)))],
                            {"bundle": rk, "segment": k, "index": jn, "along_m": round(cum + al, 3),
                             "spacing_rule": g.d.sup_rule, "max_spacing_m": spacing, "size": "41x41 post",
                             "line": line, "line_o": rnd(a.to_2d(), 4), "line_t": rnd(t.to_2d(), 4), "side": side,
                             "side_default": side0}, "PLANT")
                r.setdefault("sup_s", []).append(cum + al)
                jn += 1
            cum += L
        # header stands
    for s in ("CHWR",):
        P, D = mirror_fn("S" + wing)
        xs = [HEADER_X[k] for k in HEADER_X]
        rr = r_out("CHW", 200, True)
        for j, y in enumerate((30.0, 32.6, 34.9, 37.2)):
            c = P(sum(xs) / 4, y, Z_ROOF)
            t, n = D(0, 1, 0), D(-1, 0, 0)
            half = (max(xs) - min(xs)) / 2 + rr + 0.06
            key = f"{wing}|HDR|SUP|{j}"
            add_support(g, key, "Header Stand (2 posts, 41x41 channel)", "RF", wing, "ROOF_SUP",
                        (lambda geo, c=c, t=t, n=n, half=half: stand(geo, c, t, n, half, Z_ROOF, rr)),
                        [g.headers[(wing, k)] for k in HEADER_X], [tuple(c - n * half), tuple(c + n * half)],
                        {"bundle": f"{wing}|HDR", "index": j, "size": "41x41 / base plates"}, "PLANT")


# --------------------------------------------------------------------------- reserved coordination zones
RESERVE = [  # local SW: (name, discipline, x0, x1, y0, y1, z mode)
    ("RSV-PLB-RISER", "Plumbing (future)", 12.82, 13.24, 2.26, 2.78, "riser"),
    ("RSV-FP-RISER", "Fire protection (future)", 13.96, 14.38, 2.26, 2.78, "riser"),
    ("RSV-FP-MAIN", "Fire protection (future)", 10.0, 10.5, 9.6, 27.9, "low"),
    ("RSV-EL-TRAY", "Electrical (future)", 7.5, 7.9, 9.0, 27.9, "tray"),
]


def build_reserve(g):
    site = g.site
    for q in QUADS:
        P, D = mirror_fn(q)
        for name, disc, x0, x1, y0, y1, mode in RESERVE:
            if mode == "riser":
                zs = [(site.levels[site.occ[0]]["elevation"] + 0.1, Z_ROOF + 0.4, "ALL")]
            else:
                zs = []
                for i in site.occ:
                    lv = site.lv(i)
                    if mode == "low":
                        zs.append((lv["ceil"] + 0.02, lv["ceil"] + 0.20, lv["code"]))
                    else:
                        zs.append((lv["bs"] - 0.32, lv["bs"] - 0.05, lv["code"]))
            for z0, z1, code in zs:
                a, b = P(x0, y0, z0), P(x1, y1, z1)
                bb = [min(a.x, b.x), min(a.y, b.y), z0, max(a.x, b.x), max(a.y, b.y), z1]
                key = f"{q}|{code}|{name}"
                g.add(key=key, cls="Coordination Zone", typ="Reserved Zone - " + disc, sym="RESERVE", sys="RSV",
                      level=code if code != "ALL" else "L01-RF", wing=WING[q], net="RESERVE", dn=None, flow=0.0,
                      length=0.0, parent=None, path=[tuple(bb[:3]), tuple(bb[3:])],
                      build=(lambda geo, bb=bb: geo.box(bb[0], bb[3], bb[1], bb[4], bb[2], bb[5], mat=0)),
                      mats=["RSV_FP" if "Fire" in disc else ("RSV_PLB" if "Plumb" in disc else "RSV_EL")],
                      coll="RESERVE", size=f"{bb[3] - bb[0]:.2f} x {bb[4] - bb[1]:.2f} x {z1 - z0:.2f} m",
                      extra={"discipline": disc, "zone": name, "box": rnd(bb)}, fam="-", loc="RESERVE")
                g.reserve.append(key)


# --------------------------------------------------------------------------- generation driver
def generate(site, design, obs, loads):
    g = Gen(site, design, obs, loads)
    g.reserve = []
    for w in ("W", "E"):
        build_plant(g, w)
    for w in ("W", "E"):
        build_ahu(g, w)
    for q in QUADS:
        build_main(g, q)
    for w in ("W", "E"):
        build_plant_supports(g, w)
    for q in QUADS:
        build_roof_supports(g, q)
        build_riser_brackets(g, q)
    for i in site.occ:
        for q in QUADS:
            build_floor(g, q, i)
        for q in QUADS:
            build_floor_supports(g, q, site.code(i))
    build_reserve(g)
    return g


# =============================================================================
# 12. VALIDATION (rules H1-H9)
# =============================================================================
RULES = OrderedDict([
    ("H1", {"name": "Pipe velocity", "unit": "m/s",
            "criterion": "v <= 1.0 m/s (<= DN50), 1.5 m/s (DN65-DN150), 2.0 m/s (>= DN200)",
            "basis": "CIBSE Guide C / BSRIA BG 29 practice (noise, erosion); project criterion"}),
    ("H2", {"name": "Pressure gradient", "unit": "Pa/m", "criterion": "R <= 400 Pa/m",
            "basis": "first-pass sizing limit, Darcy-Weisbach with Swamee-Jain friction factor"}),
    ("H3", {"name": "Clash / clearance", "unit": "m",
            "criterion": "no intersection (HARD) and >= 25 mm clear from insulation / equipment outer surface (SOFT) "
                         "to Stage 1 structure and architecture (evaluated, incl. proposed openings), active Stage 2.1 "
                         "ductwork and other hydronic elements",
            "basis": "BIM coordination practice; superseded REV0 objects (Stage 2.1 and Stage 3) and hidden "
                     "builder's-work cutters excluded; a pipe and its own support / equipment connection, and the "
                     "soft clearance between consecutive parts of one continuous insulated pipe (<= 3 parts apart), "
                     "are not clashes (hard intersections there are still reported)"}),
    ("H4", {"name": "Network connectivity", "unit": "m",
            "criterion": "every element within 2 mm of its parent; every parent chain ends at a plant root",
            "basis": "model integrity"}),
    ("H5", {"name": "Flow balance", "unit": "L/s",
            "criterion": "mass balance at every tee, run and header (|error| <= 0.001 L/s); flow = return "
                         "at every terminal; plant capacity >= design load",
            "basis": "continuity"}),
    ("H6", {"name": "Equipment connections", "unit": "-",
            "criterion": "every run end within 2 mm of its equipment port; 4 connections + PICV + isolation per FCU; "
                         "pump, expansion vessel (and air separator on secondaries) per closed circuit",
            "basis": "system completeness"}),
    ("H7", {"name": "Support spacing", "unit": "m",
            "criterion": "max unsupported horizontal span <= 1.8 (<=DN20), 2.4 (<=DN32), 2.7 (<=DN50), 3.0 (<=DN80), "
                         "3.6 (DN100), 4.2 (<=DN150), 4.8 m (DN200)",
            "basis": "BS EN 806 / manufacturer tables for insulated steel pipe (indicative)"}),
    ("H8", {"name": "Reserved coordination zones", "unit": "-",
            "criterion": "no hydronic element inside a zone reserved for future plumbing, fire protection or electrical",
            "basis": "coordination strategy"}),
    ("H9", {"name": "Venting and draining", "unit": "-",
            "criterion": "automatic air vent on every crest (local high plateau), drain valve on every trough / "
                         "capped low end",
            "basis": "commissioning practice (BSRIA BG 29)"}),
])


def s1_bwo_able(name):
    u = name.upper()
    return not any(k in u for k in ("_BEAM", "_COL_", "_COL-", "COLUMN", "_CW_", "GLAZING", "MULLION", "SPANDREL", "STAIR_S"))


class Validator:
    def __init__(self, g, obs):
        self.g, self.obs = g, obs
        self.geo = {}
        self.findings = []
        self.stats = {}

    # ------------------------------------------------------------------ geometry
    def build_geometry(self):
        for sp in self.g.specs:
            if sp.cls == "Coordination Zone":
                continue
            a = Geo(0.0, 0.004)
            sp.build(a)
            e = Geo(CLEARANCE, 0.03)
            sp.build(e)
            if not a.f:
                continue
            self.geo[sp.key] = (bbox_of(a.v), BVHTree.FromPolygons(a.v, a.f), bbox_of(e.v),
                                BVHTree.FromPolygons(e.v, e.f), a.v)

    def add(self, rule, key, **kw):
        sp = self.g.by_key.get(key)
        f = {"rule": rule, "element": key}
        if sp:
            f.update(type=sp.typ, cls=sp.cls, network=sp.net, level=sp.level, wing=sp.wing, size=sp.size,
                     flow_ls=sp.flow, sys=sp.sys)
        f.update(kw)
        self.findings.append(f)

    @staticmethod
    def inside(bvh, p, reach=80.0):
        """Point-in-solid by ray parity along +x and +y (both must agree)."""
        for d in (Vector((1, 0, 0)), Vector((0, 1, 0.0001)).normalized()):
            o, n = Vector(p), 0
            while n < 64:
                hit = bvh.ray_cast(o, d, reach)
                if hit[0] is None:
                    break
                n += 1
                o = hit[0] + d * 1e-5
            if n % 2 == 0:
                return False
        return True

    def min_clear(self, verts, bvh):
        best = 9.0
        for v in verts[::max(1, len(verts) // 64)]:
            h = bvh.find_nearest(Vector(v), 0.2)
            if h[0] is not None and h[3] < best:
                best = h[3]
        return best

    # ------------------------------------------------------------------ H3
    def clashes(self):
        g, obs = self.g, self.obs
        n_pairs = 0
        for key, (bb, bvh, ebb, ebvh, verts) in self.geo.items():
            sp = g.by_key[key]
            touch = sp.extra.get("touch_obj")
            for name, kind, obb, obvh, cat in obs.query(ebb):
                if touch and name == touch:
                    continue
                n_pairs += 1
                typ = None
                if aabb_hit(bb, obb) and bvh.overlap(obvh):
                    typ = "HARD"
                elif aabb_hit(bb, obb) and self.inside(obvh, Vector(verts[0])) and \
                        self.inside(obvh, Vector(verts[len(verts) // 2])):
                    typ = "HARD"
                elif ebvh.overlap(obvh):
                    typ = "SOFT"
                if typ:
                    cl = 0.0 if typ == "HARD" else round(self.min_clear(verts, obvh), 4)
                    if typ == "SOFT" and cl >= CLEARANCE:
                        cl = round(CLEARANCE - 0.001, 4)        # curved-surface sampling: envelope test governs
                    ib = [max(bb[k], obb[k]) for k in range(3)] + [min(bb[k + 3], obb[k + 3]) for k in range(3)]
                    pt = [(ib[k] + ib[k + 3]) / 2 if ib[k] <= ib[k + 3] else (bb[k] + bb[k + 3]) / 2 for k in range(3)]
                    self.add("H3", key, other=name, other_kind=kind, other_cat=cat, clash=typ,
                             measured=cl, limit=CLEARANCE, unit="m", point=rnd(pt), bbox=rnd(bb), other_bbox=rnd(obb))
        # hydronic vs hydronic
        gh = GridHash(2.0)
        keys = list(self.geo)
        for idx, k in enumerate(keys):
            gh.insert(idx, self.geo[k][2])
        par = {sp.key: sp.parent for sp in g.specs}
        pos = {}                                     # element -> (run, index along the run)
        for rk, r in g.runs.items():
            for j, k in enumerate(r["keys"]):
                pos[k] = (rk, j)
        seen = set()
        for ia, ka in enumerate(keys):
            bba, bvha, ebba, ebvha, va = self.geo[ka]
            spa = g.by_key[ka]
            for ib in gh.query(ebba):
                if ib <= ia:
                    continue
                kb = keys[ib]
                bbb, bvhb, ebbb, ebvhb, vb = self.geo[kb]
                if not aabb_hit(ebba, bbb):
                    continue
                spb = g.by_key[kb]
                pa, pb = par.get(ka), par.get(kb)
                if pa == kb or pb == ka or (pa and pa == pb) or par.get(pa) == kb or par.get(pb) == ka:
                    continue
                if (spa.group in spb.excl) or (spb.group in spa.excl):
                    continue
                if spa.extra.get("touch_eq") == kb or spb.extra.get("touch_eq") == ka:
                    continue
                if spa.cls == "Pipe Support" and spb.cls == "Pipe Support":
                    continue
                n_pairs += 1
                typ = None
                if aabb_hit(bba, bbb) and bvha.overlap(bvhb):
                    typ = "HARD"
                elif ebvha.overlap(bvhb) or ebvhb.overlap(bvha):
                    typ = "SOFT"
                if typ == "SOFT" and ka in pos and kb in pos and pos[ka][0] == pos[kb][0] and \
                        abs(pos[ka][1] - pos[kb][1]) <= 3:
                    typ = None      # consecutive parts of one continuous insulated pipe (HARD still reported)
                if typ and (ka, kb) not in seen:
                    seen.add((ka, kb))
                    cl = 0.0 if typ == "HARD" else round(min(self.min_clear(va, bvhb), self.min_clear(vb, bvha)), 4)
                    if typ == "SOFT" and cl >= CLEARANCE:
                        cl = round(CLEARANCE - 0.001, 4)
                    ib_ = [max(bba[k], bbb[k]) for k in range(3)] + [min(bba[k + 3], bbb[k + 3]) for k in range(3)]
                    pt = [(ib_[k] + ib_[k + 3]) / 2 if ib_[k] <= ib_[k + 3] else (bba[k] + bba[k + 3]) / 2 for k in range(3)]
                    self.add("H3", ka, other=kb, other_kind="HYD", other_cat=spb.typ, clash=typ, measured=cl,
                             limit=CLEARANCE, unit="m", point=rnd(pt), bbox=rnd(bba), other_bbox=rnd(bbb))
        self.stats["clash_pairs_tested"] = n_pairs

    # ------------------------------------------------------------------ H1 / H2
    def hydraulic(self):
        for sp in self.g.specs:
            if sp.cls != "Pipe" or not sp.flow or sp.flow <= 0:
                continue
            v, r = hydraulics(sp.flow, sp.dn, sp.fam)
            if v > v_limit(sp.dn) + 1e-9:
                self.add("H1", sp.key, measured=round(v, 3), limit=v_limit(sp.dn), unit="m/s", point=rnd(sp.path[0]))
            if r > GRADIENT_LIMIT + 1e-6:
                self.add("H2", sp.key, measured=round(r, 1), limit=GRADIENT_LIMIT, unit="Pa/m", point=rnd(sp.path[0]))

    # ------------------------------------------------------------------ H4
    def connectivity(self):
        g = self.g
        roots = {k for k in g.equipment if g.by_key[k].typ in ("Air-Cooled Glycol Chiller", "Condensing Boiler Cascade")
                 or (g.by_key[k].typ == "Plate Heat Exchanger")}
        ok = bad = 0
        bbox = {k: v[0] for k, v in self.geo.items()}
        for sp in g.specs:
            if sp.cls in ("Pipe Support", "Coordination Zone") or sp.key in roots:
                continue
            if not sp.parent:
                self.add("H4", sp.key, measured=None, limit=CONTACT_GAP, unit="m", detail="no parent",
                         point=rnd(sp.path[0]))
                bad += 1
                continue
            gap = aabb_gap(bbox[sp.key], bbox[sp.parent]) if sp.key in bbox and sp.parent in bbox else 9.9
            chain, k, n = set(), sp.key, 0
            while k and k not in roots and n < 5000:
                if k in chain:
                    break
                chain.add(k)
                k = g.by_key[k].parent if k in g.by_key else None
                n += 1
            if gap > CONTACT_GAP or k not in roots:
                self.add("H4", sp.key, measured=round(gap, 4), limit=CONTACT_GAP, unit="m",
                         detail="gap to parent" if gap > CONTACT_GAP else "no path to a plant root", point=rnd(sp.path[0]))
                bad += 1
            else:
                ok += 1
        self.stats["connectivity"] = {"elements_checked": ok + bad, "connected": ok, "failed": bad,
                                      "roots": sorted(roots)}

    # ------------------------------------------------------------------ H5
    def flow_balance(self):
        g = self.g
        err, checks = 0, 0
        term = {}
        for key, r in g.runs.items():
            checks += 1
            taps = [nd[4]["f"]["q"] for nd in r["nodes"] if nd[2] == "tee"]
            end_q = r["flows"][-1]
            if abs(r["flows"][0] - sum(taps) - end_q) > 1e-3:
                self.add("H5", r["keys"][0], measured=round(r["flows"][0] - sum(taps) - end_q, 4), limit=0.001,
                         unit="L/s", detail="run mass balance", point=rnd(r["V"][0]))
                err += 1
            if r["end"] == "cap" and abs(end_q) > 1e-3:
                self.add("H5", r["keys"][-1], measured=round(end_q, 4), limit=0.001, unit="L/s",
                         detail="flow left at a capped end", point=rnd(r["V"][-1]))
                err += 1
            for nd in r["nodes"]:
                if nd[2] == "tee":
                    tap = nd[4]["f"]
                    br = [k2 for k2, r2 in g.runs.items() if r2["keys"] and g.by_key[r2["keys"][0]].parent == f"{key}|T|{tap['name']}"]
                    checks += 1
                    if not br:
                        self.add("H5", f"{key}|T|{tap['name']}", measured=tap["q"], limit=0.001, unit="L/s",
                                 detail="tee without branch run", point=rnd(r["V"][0]))
                        err += 1
                    elif abs(g.runs[br[0]]["flows"][0] - tap["q"]) > 1e-3 and not br[0].endswith("|EV"):
                        self.add("H5", br[0] + "|P", measured=round(g.runs[br[0]]["flows"][0] - tap["q"], 4),
                                 limit=0.001, unit="L/s", detail="branch flow != tee off-take", point=rnd(r["V"][0]))
                        err += 1
        # terminals: flow = return
        for fk in g.fcus:
            fs = g.by_key[fk]
            qs = {p["sys"]: g.runs[f"{fk}|{p['sys']}"]["flows"][0] for p in fs.ports}
            checks += 2
            for a, b in (("CHWF", "CHWR"), ("HWF", "HWR")):
                if abs(qs[a] - qs[b]) > 1e-3:
                    self.add("H5", fk, measured=round(qs[a] - qs[b], 4), limit=0.001, unit="L/s",
                             detail="terminal flow != return", point=rnd(fs.path[0]))
                    err += 1
        # headers and plant capacity
        for (w, s), hk in g.headers.items():
            out = sum(g.runs[k]["flows"][0] for k in g.runs if g.runs[k]["keys"]
                      and g.by_key[g.runs[k]["keys"][0]].parent == hk)
            inn = g.runs[f"{w}|{s}|PRI"]["flows"][0]
            checks += 1
            if abs(out - inn) > 1e-3:
                self.add("H5", hk, measured=round(inn - out, 4), limit=0.001, unit="L/s", detail="header balance",
                         point=rnd(g.by_key[hk].path[0]))
                err += 1
        for w, pl in g.loads["plant"].items():
            checks += 2
            if pl["chiller_nominal_kW"] < pl["design_cooling_kW"]:
                self.add("H5", f"{w}|EQ|CH", measured=pl["chiller_nominal_kW"], limit=pl["design_cooling_kW"],
                         unit="kW", detail="chiller capacity", point=[0, 0, 0])
                err += 1
            if 2 * pl["boiler_module_kW"] < pl["design_heating_kW"]:
                self.add("H5", f"{w}|EQ|BC", measured=2 * pl["boiler_module_kW"], limit=pl["design_heating_kW"],
                         unit="kW", detail="boiler capacity", point=[0, 0, 0])
                err += 1
        self.stats["flow_balance"] = {"checks": checks, "errors": err}

    # ------------------------------------------------------------------ H6
    def equipment(self):
        g = self.g
        ok, bad = 0, 0
        for c in g.connections:
            eq = c["equipment"]
            if eq.startswith("HVAC:"):
                ob = bpy.data.objects.get(eq[5:])
                p = Vector(c["point"])
                good = False
                if ob:
                    bb = bbox_of([ob.matrix_world @ Vector(v) for v in ob.bound_box])
                    good = (bb[1] - 0.01 <= p.y <= bb[4] + 0.01 and bb[2] <= p.z <= bb[5]
                            and min(abs(p.x - (bb[0] + 0.06)), abs(p.x - (bb[3] - 0.06))) <= 0.003)
                gap = 0.0 if good else 9.9
            else:
                pp = port_of(g, eq, c["port"])
                gap = (Vector(c["point"]) - pp).length
            if gap > CONTACT_GAP:
                self.add("H6", c["element"], measured=round(gap, 4), limit=CONTACT_GAP, unit="m",
                         detail=f"{c['end']} not at {eq}:{c['port']}", point=rnd(c["point"]))
                bad += 1
            else:
                ok += 1
        for fk in g.fcus:
            fs = g.by_key[fk]
            names = sorted(p["sys"] for p in fs.ports)
            valves = defaultdict(list)
            for s in LANES:
                for nd in g.runs[f"{fk}|{s}"]["nodes"]:
                    if nd[2] == "valve":
                        valves[s].append(nd[4]["f"]["typ"])
            need = (names == sorted(LANES) and all("Isolation Valve (Ball)" in valves[s] for s in LANES)
                    and all("Control Valve (2-Port PICV)" in valves[s] for s in ("CHWR", "HWR")))
            if not need:
                self.add("H6", fk, measured=None, limit=None, unit="-", detail="FCU connection set incomplete",
                         point=rnd(fs.path[0]))
                bad += 1
            else:
                ok += 1
        for w in ("W", "E"):
            for circ, runs, need_sep in (("CHG", ["CHGF", "CHGR"], False), ("PHW", ["PHWF", "PHWR"], False),
                                         ("CHW", ["CHWF", "CHWR"], True), ("LTHW", ["HWF", "HWR"], True)):
                typs = []
                for s in runs:
                    for nd in g.runs[f"{w}|{s}|PRI"]["nodes"]:
                        if nd[2] == "valve":
                            typs.append(nd[4]["f"]["typ"])
                has_ev = f"{w}|EQ|EV-{circ}" in g.by_key
                good = ("Pump (Twin-Head Inline)" in typs and has_ev and
                        (not need_sep or "Air & Dirt Separator" in typs))
                if not good:
                    self.add("H6", f"{w}|{runs[0]}|PRI|P", measured=None, limit=None, unit="-",
                             detail=f"{circ} circuit incomplete", point=[0, 0, 0])
                    bad += 1
                else:
                    ok += 1
        self.stats["equipment_connections"] = {"checked": ok + bad, "ok": ok, "failed": bad}

    # ------------------------------------------------------------------ H7
    def supports(self):
        g = self.g
        n = 0
        for key, bi in g.bundle_info.items():
            if key[1] == "MAIN":
                pts = [c for k, a, c in bi.get("sup_pts", [])]
                runs = bi["runs"]
                horiz_only = True
            else:
                pts = [c for k, a, c in bi.get("sup_pts", [])]
                runs = bi["runs"]
                horiz_only = False
            for rk in runs:
                n += self.span_check(rk, pts, roof_main=(key[1] == "MAIN"))
        for rk, r in g.runs.items():
            if r["loc"] == "PLANT" and not rk.endswith("|EV"):
                hl = sum((r["V"][k + 1] - r["V"][k]).length for k in range(len(r["V"]) - 1)
                         if abs(r["V"][k + 1].z - r["V"][k].z) < 1e-3)
                if hl >= 1.0:
                    n += self.span_check(rk, None)
        self.stats["support_runs_checked"] = n

    def span_check(self, rk, pts, roof_main=False):
        r = self.g.runs[rk]
        V, cum = r["V"], r["cum"]
        if roof_main:                                   # only the roof part: up to the riser drop
            j = next(k for k in range(len(V) - 1) if abs(V[k + 1].z - V[k].z) > 1e-3)
            L_end = cum[j]
        else:
            L_end = r["L"]
        if pts is None:
            ss = list(r.get("sup_s", []))
        else:
            ss = [poly_project(V, Vector(p), plan=False) for p in pts]
            ss = [s for s, p in zip(ss, pts) if (self.point_at(r, s) - Vector(p)).to_2d().length < 1.0
                  and abs(self.point_at(r, s).z - Vector(p).z) < 0.5]
        # vertical stretches and the run ends count as supported points
        fixed = [0.0, L_end]
        for k in range(len(V) - 1):
            if abs(V[k + 1].z - V[k].z) > 1e-3 and cum[k] < L_end:
                fixed += [cum[k], min(cum[k + 1], L_end)]
        allp = sorted(set([round(s, 4) for s in ss + fixed if s <= L_end + 1e-6]))
        bad = 0
        for a, b in zip(allp, allp[1:]):
            mid = (a + b) / 2
            if self.is_vertical(r, mid):
                continue
            k = sum(1 for t in r["tap_s"] if t < mid)
            dn = min(r["dns"][max(0, k - 1):k + 1] or r["dns"])
            lim = support_spacing(dn)
            if b - a > lim + 0.05:
                el = self.elem_at(r, mid)
                p = self.point_at(r, mid)
                self.add("H7", el, measured=round(b - a, 3), limit=lim, unit="m", point=rnd(p), run=rk,
                         span=[round(a, 3), round(b, 3)])
                bad += 1
        return 1

    @staticmethod
    def point_at(r, s):
        V, cum = r["V"], r["cum"]
        for k in range(len(V) - 1):
            if s <= cum[k + 1] + 1e-9:
                ln = cum[k + 1] - cum[k]
                return V[k] + (V[k + 1] - V[k]) * ((s - cum[k]) / ln if ln > 1e-9 else 0)
        return V[-1].copy()

    @staticmethod
    def is_vertical(r, s):
        V, cum = r["V"], r["cum"]
        for k in range(len(V) - 1):
            if cum[k] - 1e-9 <= s <= cum[k + 1] + 1e-9:
                return abs(V[k + 1].z - V[k].z) > 1e-3
        return False

    def elem_at(self, r, s):
        best, bd = r["keys"][0], 9e9
        p = self.point_at(r, s)
        for k in r["keys"]:
            sp = self.g.by_key[k]
            if sp.cls != "Pipe":
                continue
            a, b = Vector(sp.path[0]), Vector(sp.path[-1])
            d = (b - a)
            t = 0.0 if d.length < 1e-9 else max(0.0, min(1.0, (p - a).dot(d) / d.length_squared))
            dist = (a + d * t - p).length
            if dist < bd:
                best, bd = k, dist
        return best

    # ------------------------------------------------------------------ H8
    def reserve(self):
        g = self.g
        zones = [(k, g.by_key[k].extra["box"]) for k in g.reserve]
        hv_hits = 0
        for zk, bb in zones:
            for key, (ebb, bvh, _, _, verts) in self.geo.items():
                sp = g.by_key[key]
                if sp.cls == "Coordination Zone" or not aabb_hit(ebb, bb):
                    continue
                vs = [(bb[0], bb[1], bb[2]), (bb[3], bb[1], bb[2]), (bb[3], bb[4], bb[2]), (bb[0], bb[4], bb[2]),
                      (bb[0], bb[1], bb[5]), (bb[3], bb[1], bb[5]), (bb[3], bb[4], bb[5]), (bb[0], bb[4], bb[5])]
                zb = BVHTree.FromPolygons(vs, BOX_FACES)
                if bvh.overlap(zb) or all(bb[k] <= verts[0][k] <= bb[k + 3] for k in range(3)):
                    self.add("H8", key, other=zk, measured=None, limit=None, unit="-", point=rnd(verts[0]))
            for name, kind, obb, obvh, cat in self.obs.query(bb):
                if kind == "HVAC":
                    hv_hits += 1
        self.stats["reserve_zones"] = {"zones": len(zones), "hvac_objects_touching_zones_info": hv_hits}

    # ------------------------------------------------------------------ H9
    def venting(self):
        g = self.g
        for rk, r in g.runs.items():
            V = r["V"]
            levels = []                    # (z, s0, s1) plateaus along the run
            for k in range(len(V) - 1):
                if abs(V[k + 1].z - V[k].z) < 1e-4:
                    levels.append([V[k].z, r["cum"][k], r["cum"][k + 1]])
            prof = [[V[0].z, 0.0, 0.0]] + levels + [[V[-1].z, r["L"], r["L"]]]
            merged = []
            for p in prof:
                if merged and abs(merged[-1][0] - p[0]) < 1e-4:
                    merged[-1][2] = max(merged[-1][2], p[2])
                else:
                    merged.append(list(p))
            devices = [(nd[0], nd[1], nd[4]["f"]["typ"]) for nd in r["nodes"] if nd[2] == "valve"]
            for j, (z, s0, s1) in enumerate(merged):
                if j == 0:
                    continue
                last = j == len(merged) - 1
                zp = merged[j - 1][0]
                if last:
                    if r["end"] != "cap":
                        continue
                    need = "Drain Valve" if z < zp else ("Automatic Air Vent" if z > zp else None)
                else:
                    zn = merged[j + 1][0]
                    need = ("Automatic Air Vent" if (z > zp and z > zn) else
                            ("Drain Valve" if (z < zp and z < zn) else None))
                if not need:
                    continue
                lo, hi = s0 - 0.6, s1 + 0.01
                if last:
                    lo = min(lo, r["cum"][-2] - 0.01)
                if not any(d[2] == need and lo <= (d[0] + d[1]) / 2 <= hi for d in devices):
                    s = (s0 + s1) / 2
                    p = self.point_at(r, s)
                    el = self.elem_at(r, s) if any(g.by_key[k].cls == "Pipe" for k in r["keys"]) else r["keys"][0]
                    self.add("H9", el, measured=None, limit=None, unit="-", detail=f"{need} missing",
                             need=need, run=rk, at=rnd(p), plateau=[round(s0, 3), round(s1, 3)], point=rnd(p))

    # ------------------------------------------------------------------ all
    def run_all(self):
        t0 = time.time()
        self.build_geometry()
        self.clashes()
        self.hydraulic()
        self.connectivity()
        self.flow_balance()
        self.equipment()
        self.supports()
        self.reserve()
        self.venting()
        worst = {}
        rest = []
        for f in self.findings:                      # one H7 finding per element (worst span)
            if f["rule"] == "H7":
                if f["element"] not in worst or f["measured"] > worst[f["element"]]["measured"]:
                    worst[f["element"]] = f
            else:
                rest.append(f)
        self.findings = rest + list(worst.values())
        by = defaultdict(int)
        for f in self.findings:
            by[f["rule"]] += 1
        self.stats["by_rule"] = {r: by.get(r, 0) for r in RULES}
        self.stats["seconds"] = round(time.time() - t0, 1)
        return self.findings


# =============================================================================
# 13. AUTOMATIC CORRECTIONS (never relax a rule - change the design or report)
# =============================================================================
def run_of(key):
    """Run key of an element key (pipes, fittings, valves)."""
    for sep in ("|P|", "|T|", "|V|", "|CAP"):
        if sep in key:
            return key.split(sep)[0]
    parts = key.split("|")
    return "|".join(parts[:-1]) if len(parts) > 1 else key


def bundle_of(rk):
    p = rk.split("|")
    if len(p) == 4 and p[2] in ("E", "W", "SP") and p[3] in LANES:
        return f"{p[0]}|{p[1]}|{p[2]}"
    return None


def fcu_of(key):
    if "|FCU-" in key:
        p = key.split("|")
        return "|".join(p[:3])
    return None


def owner_group(g, key):
    sp = g.by_key.get(key)
    if sp is None:
        return key
    if sp.cls == "Pipe Support":
        return "SUP:" + sp.extra.get("bundle", key)
    f = fcu_of(key)
    if f:
        return f
    if sp.cls == "Mechanical Equipment" and sp.loc == "PLANT":
        return key
    rk = run_of(key)
    return bundle_of(rk) or rk


class Corrector:
    def __init__(self, g, v, design, obs, rnd_no):
        self.g, self.v, self.d0, self.obs, self.rnd = g, v, design, obs, rnd_no
        self.d = design.copy()
        self.actions = []
        self.fstatus = {}        # finding index -> (action id | None, note)

    def act(self, kind, title, params, findings):
        aid = f"R{self.rnd}-A{len(self.actions) + 1:03d}"
        self.actions.append({"id": aid, "round": self.rnd, "kind": kind, "title": title, "parameters": params,
                             "findings": findings})
        for i in findings:
            self.fstatus[i] = (aid, kind)
        return aid

    def unresolved(self, i, note):
        if i not in self.fstatus:
            self.fstatus[i] = (None, note)

    # ------------------------------------------------------------------ helpers
    def obstacle_bbox(self, f):
        return f.get("other_bbox")

    def local_extent(self, P, seg, bb):
        a, b = P(bb[0], bb[1], bb[2]), P(bb[3], bb[4], bb[5])
        if seg.axis == "x":
            c0, c1 = sorted((a.x, b.x))
        else:
            c0, c1 = sorted((a.y, b.y))
        a0, a1 = sorted((seg.along(c0), seg.along(c1)))
        return a0, a1

    def bundle_segment(self, bi, P, point):
        lp = P(*point).to_2d()
        best, bk = 9e9, 0
        for k in range(len(bi["V"]) - 1):
            seg = Seg(bi["V"][k], bi["V"][k + 1])
            a = max(0.0, min(seg.L, (lp - seg.a).dot(seg.t)))
            dd = (seg.a + seg.t * a - lp).length
            if dd < best:
                best, bk = dd, k
        return bk

    def gridlines_in(self, seg, a0, a1):
        c0, c1 = sorted((seg.coord(a0), seg.coord(a1)))
        bay = self.g.site.bay
        out = []
        gl = math.ceil(c0 / bay - 1e-9)
        while gl * bay <= c1 + 1e-9:
            out.append(seg.along(gl * bay))
            gl += 1
        return out

    # ------------------------------------------------------------------ strategies
    def try_hop(self, idxs, bkey, f):
        g = self.g
        q, code, b = bkey.split("|")
        bi = g.bundle_info[(q, code, b)]
        P = bi["P"]
        obb = f["other_bbox"]
        k = self.bundle_segment(bi, P, f["point"])
        seg = Seg(bi["V"][k], bi["V"][k + 1])
        o0, o1 = self.local_extent(P, seg, obb)
        rmax = max(r_out(fam_of(g.runs[rk]["sys"]), max(g.runs[rk]["dns"]), False) for rk in bi["runs"])
        R = max(elbow_r(fam_of(g.runs[rk]["sys"]), max(g.runs[rk]["dns"]), False) for rk in bi["runs"])
        if obb[5] + CLEARANCE + rmax > bi["zH"] + 1e-6:
            return "duct top too high for a hop inside the beam depth (no vertical room)"
        if obb[2] < bi["z"] - 0.5:
            return "obstacle extends far below the service tier"
        a0, a1 = o0 - CLEARANCE - rmax - 0.03, o1 + CLEARANCE + rmax + 0.03
        for h in self.d.hops.get(bkey, []):                       # merge with existing hops
            if h[0] == k and not (a1 < h[1] - 2 * R - 0.1 or a0 > h[2] + 2 * R + 0.1):
                a0, a1 = min(a0, h[1]), max(a1, h[2])
        lo = 0.30 + R if k == 0 else 0.25 + 2 * R + rmax
        hi = seg.L - (0.25 + 2 * R + rmax)
        if a0 - R < lo or a1 + R > hi:
            return "no straight length for a hop (too close to a corner or the bundle end)"
        for kk, f0, f1 in bi["fcus"]:
            if kk == k and not (a1 + R < f0 - 0.6 or a0 - R > f1 + 0.1):
                return "hop would collide with a fan coil unit or its branches"
        for gl in self.gridlines_in(seg, a0 - R - 0.25, a1 + R + 0.25):
            return "hop would cross a beam line (no room above the service tier)"
        hops = [h for h in self.d.hops.get(bkey, []) if not (h[0] == k and a0 <= h[1] and h[2] <= a1)]
        hops.append((k, round(a0, 3), round(a1, 3)))
        self.d.hops[bkey] = sorted(hops)
        mid = (a0 + a1) / 2
        for rk in bi["runs"]:
            s = g.runs[rk]["sys"]
            p = seg.pt(mid, bi["o"][s])
            w = P(p.x, p.y, bi["zH"])
            self.d.aav[rk] = [x for x in self.d.aav[rk] if not x["name"].startswith(f"AAVH{k}_{int(mid * 100)}")]
            self.d.aav[rk].append({"kind": "valve", "typ": "Automatic Air Vent", "at": tuple(w),
                                   "name": f"AAVH{k}_{int(mid * 100)}", "w": (0, 0, 1)})
        self.act("hop", f"Raise bundle {bkey} over {f['other']} (hop into the beam bay, air vents at the crest)",
                 {"bundle": bkey, "segment": k, "along_m": [round(a0, 3), round(a1, 3)], "tier_m": round(bi["zH"], 3),
                  "obstacle": f["other"]}, idxs)
        return None

    def try_fcu_shift(self, idxs, fk, f):
        g = self.g
        q, code, nm = fk.split("|")
        name = nm[4:]
        b = next(x[1] for x in FCU_DEF if x[0] == name)
        bi = g.bundle_info[(q, code, b)]
        P = bi["P"]
        idx = BUNDLE_FCUS[b].index(name)
        k_f, f0, f1 = bi["fcus"][idx]
        seg = Seg(bi["V"][k_f], bi["V"][k_f + 1])
        o0, o1 = self.local_extent(P, seg, f["other_bbox"])
        span0, span1 = f0 - (FCU_LEAD - FCU_TAP) - 0.06, f1 + 0.03
        need = []
        if o1 + 0.035 > span0 and o0 - 0.035 < span1:
            need = [o1 + 0.035 - span0, o0 - 0.035 - span1]
        else:
            return "no along-strip overlap - not correctable by shifting"
        bay = g.site.bay
        cur = self.d.fcu_shift.get(fk, 0.0)
        best = None
        for dlt in sorted(need, key=abs):
            s0, s1 = span0 + dlt, span1 + dlt
            c0, c1 = sorted((seg.coord(s0), seg.coord(s1)))
            gl0 = math.floor(seg.coord((f0 + f1) / 2) / bay)
            lo_c, hi_c = gl0 * bay + 0.2 + CLEARANCE, (gl0 + 1) * bay - 0.2 - CLEARANCE
            if c0 < lo_c or c1 > hi_c:
                continue
            others = [x for j, x in enumerate(bi["fcus"]) if j != idx and x[0] == k_f]
            if any(not (s1 + 0.3 < x[1] - 0.5 or s0 - 0.3 > x[2]) for x in others):
                continue
            if any(h[0] == k_f and not (s1 + 0.3 < h[1] or s0 - 0.3 > h[2]) for h in bi["hops"]):
                continue
            if s0 < 0.4 or (name != BUNDLE_FCUS[b][-1] and s1 > seg.L - 0.4):
                continue
            best = dlt
            break
        if best is None:
            return "no free position for the fan coil unit inside its beam bay"
        self.d.fcu_shift[fk] = round(cur + best, 3)
        self.act("fcu_shift", f"Shift {fk} by {best:+.2f} m along its strip to clear {f['other']}",
                 {"fcu": fk, "shift_m": round(cur + best, 3), "obstacle": f["other"]}, idxs)
        return None

    def other_bvh(self, f):
        if f.get("other_kind") == "HYD":
            gg = self.v.geo.get(f["other"])
            return gg[1] if gg else None
        j = self.obs.index.get(f.get("other"))
        return self.obs.items[j][3] if j is not None else None

    def blocked_interval(self, sp, bvhs, t, reach=1.6, step=0.04):
        """Nearest clear positions of a support (clearance envelope) on both sides along
        its line, found by shifting its geometry against the obstacles it clashes with."""
        e = Geo(CLEARANCE, 0.03)
        sp.build(e)
        base = [Vector(v) for v in e.v]
        t3 = Vector((t.x, t.y, 0.0))

        def clear(dlt):
            b = BVHTree.FromPolygons([v + t3 * dlt for v in base], e.f)
            return not any(b.overlap(o) for o in bvhs)
        out = []
        for sg in (-1, 1):
            d, found = step, None
            while d <= reach + 1e-9:
                if clear(sg * d):
                    found = sg * d
                    break
                d += step
            out.append(found)
        return out

    def try_support_shift(self, items, sk):
        """Keep the blocked stretch of the support line clear (later revisions re-space the
        supports around it). A plant post facing a parallel pipe or beam is turned to the
        other side first; a clevis set that still clashes blocks the stretch for all hangers."""
        sp = self.g.by_key[sk]
        m = sp.extra
        line = m.get("line")
        idxs = [i for i, _ in items]
        if not line:
            return "fixed support (riser bracket / riser exit / header stand) - relocate manually"
        t = Vector(m["line_t"])
        o = Vector(m["line_o"])
        mid = sum((Vector(p) for p in sp.path), Vector((0, 0, 0))) / len(sp.path)
        a_sup = (mid.to_2d() - o).dot(t)
        bvhs = [b for b in (self.other_bvh(f) for _, f in items) if b is not None]
        others = sorted({f.get("other") for _, f in items})
        if not bvhs:
            return "obstacle geometry not available"
        lo_d, hi_d = self.blocked_interval(sp, bvhs, t)
        if lo_d is None and hi_d is None:
            if "side" in m and line not in self.d.sup_side:
                self.d.sup_side[line] = -m["side_default"]
                self.act("support_flip", f"Turn the stand arms on {line} to the other side (parallel obstacle)",
                         {"line": line, "support": sk, "side": -m["side_default"], "obstacles": others}, idxs)
                return None
            return ("no clear support position within 1.6 m along the line - dedicated support or manual "
                    "coordination required")
        a0 = a_sup + (lo_d if lo_d is not None else -1.6)
        a1 = a_sup + (hi_d if hi_d is not None else 1.6)
        iv = (round(a0, 3), round(a1, 3))
        store = self.d.sup_forbid_hard if sp.typ.startswith("Clevis") else self.d.sup_forbid
        if any(f0 <= iv[0] + 1e-3 and iv[1] - 1e-3 <= f1 for f0, f1 in store.get(line, [])):
            return "support position already constrained - manual coordination required"
        store[line].append(iv)
        self.act("support_relocate", f"Re-space the supports on {line} clear of {others[0]}",
                 {"line": line, "support": sk, "keep_clear_along_m": list(iv),
                  "hanger_types": "none" if store is self.d.sup_forbid_hard else "clevis only", "obstacles": others},
                 idxs)
        return None

    def try_valve_shift(self, idxs, vk, f):
        rk, nm = vk.split("|V|")
        key = f"{rk}|{nm}"
        cur = self.d.valve_shift.get(key, 0.0)
        seq = [0.25, -0.25, 0.5, -0.5]
        tried = self.d0.log.count(("valve", key))
        if tried >= len(seq):
            return "no free valve position"
        self.d.valve_shift[key] = seq[tried]
        self.d.log.append(("valve", key))
        self.act("valve_shift", f"Move {vk} by {seq[tried]:+.2f} m", {"valve": vk, "shift_m": seq[tried]}, idxs)
        return None

    def bwo(self, groups):
        """Proposed openings (builder's work) in walls / slabs crossed by pipework."""
        for obj, items in groups.items():
            boxes = []
            for i, f in items:
                bb, ob = f["bbox"], f["other_bbox"]
                ib = [max(bb[k], ob[k]) for k in range(3)] + [min(bb[k + 3], ob[k + 3]) for k in range(3)]
                ext = [bb[k + 3] - bb[k] for k in range(3)]
                ax = max(range(3), key=lambda k: ext[k])            # pipe axis
                box = []
                for k in range(3):
                    if k == ax:
                        box.append((ob[k] - 0.05, ob[k + 3] + 0.05) if ob[k + 3] - ob[k] < 0.6 else (ib[k] - 0.05, ib[k + 3] + 0.05))
                    else:
                        box.append((bb[k] - CLEARANCE - 0.015, bb[k + 3] + CLEARANCE + 0.015))
                boxes.append([box[0][0], box[1][0], box[2][0], box[0][1], box[1][1], box[2][1]])
            for old in self.d.bwo.get(obj, []):
                boxes.append(list(old))
            merged = True
            while merged:                                            # cluster into rectangular openings
                merged = False
                for a in range(len(boxes)):
                    for b in range(a + 1, len(boxes)):
                        A, B = boxes[a], boxes[b]
                        if all(A[k] - 0.15 <= B[k + 3] and B[k] - 0.15 <= A[k + 3] for k in range(3)):
                            boxes[a] = [min(A[k], B[k]) for k in range(3)] + [max(A[k + 3], B[k + 3]) for k in range(3)]
                            boxes.pop(b)
                            merged = True
                            break
                    if merged:
                        break
            self.d.bwo[obj] = [rnd(x, 3) for x in boxes]
            self.act("bwo", f"Proposed opening(s) in {obj} for pipework (requires structural approval)",
                     {"object": obj, "openings": self.d.bwo[obj]}, [i for i, f in items])

    # ------------------------------------------------------------------ plan
    def plan(self):
        g, F = self.g, self.v.findings
        h1 = [(i, f) for i, f in enumerate(F) if f["rule"] in ("H1", "H2")]
        sized = set()
        for i, f in h1:
            sp = g.by_key[f["element"]]
            rk = run_of(sp.key)
            k = sp.extra.get("section", 0)
            new = size_pipe(sp.flow, sp.fam, "full")
            if new > sp.dn:
                self.d.dn[(rk, k)] = max(new, self.d.dn.get((rk, k), 0))
                sized.add(i)
            else:
                self.unresolved(i, "largest pipe size reached")
        if sized:
            self.act("resize", "Re-size pipe sections to meet velocity and pressure-gradient limits",
                     {"sections": sorted({f"{run_of(F[i]['element'])}#{g.by_key[F[i]['element']].extra.get('section', 0)}"
                                          for i in sized}), "rule": "smallest DN meeting H1 and H2"}, sorted(sized))
        h7 = [i for i, f in enumerate(F) if f["rule"] == "H7"]
        if h7:
            if self.d.sup_rule == "rev0":
                self.d.sup_rule = "code"
                self.act("support_spacing", "Re-space hangers and stands to the DN-based maximum spacing table",
                         {"rule": "max span by DN (see H7)"}, h7)
            else:
                for i in h7:
                    self.unresolved(i, "span still exceeded after re-spacing (forced by obstacles) - add support manually")
        h9 = [(i, f) for i, f in enumerate(F) if f["rule"] == "H9"]
        for i, f in h9:
            rk = f["run"]
            r = g.runs[rk]
            need = f["need"]
            L = valve_len(need, max(r["dns"]))
            s0, s1 = f["plateau"]
            R = elbow_r(r["fam"], max(r["dns"]), True)
            ok_s = None
            cands = [(s0 + s1) / 2 + d for d in (0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.9, -0.9)]
            if s1 - s0 < 1e-6:
                cands = [s0 - R - L / 2 - 0.05, s0 - R - L / 2 - 0.25]
            for c in cands:
                if s1 - s0 > 1e-6 and not (s0 + R + L / 2 + 0.03 <= c <= s1 - R - L / 2 - 0.03):
                    continue
                if any(not (c + L / 2 + 0.03 < nd[0] or c - L / 2 - 0.03 > nd[1]) for nd in r["nodes"]):
                    continue
                ok_s = c
                break
            if ok_s is None:
                self.unresolved(i, f"no free straight length for the {need.lower()}")
                continue
            p = Validator.point_at(r, ok_s)
            n_ = len(self.d.aav[rk]) + 1
            self.d.aav[rk].append({"kind": "valve", "typ": need, "at": tuple(p),
                                   "name": ("AAV" if need.startswith("Auto") else "DRN") + f"X{n_}", "w": (0, 0, 1)})
            self.act("vent_drain", f"Add {need.lower()} on {rk}", {"run": rk, "device": need, "at": rnd(p)}, [i])
        # clashes
        h3 = [(i, f) for i, f in enumerate(F) if f["rule"] == "H3"]
        bwo_groups = defaultdict(list)
        hop_groups = defaultdict(list)
        fcu_groups = defaultdict(list)
        sup_groups = defaultdict(list)
        val_groups = defaultdict(list)
        for i, f in h3:
            a = g.by_key[f["element"]]
            kind = f["other_kind"]
            other = f["other"]
            ob = g.by_key.get(other) if kind == "HYD" else None
            sup = a.key if a.cls == "Pipe Support" else (ob.key if ob is not None and ob.cls == "Pipe Support" else None)
            if sup:
                ff = f if a.cls == "Pipe Support" else dict(f, other_bbox=f["bbox"], other=a.key)
                sup_groups[sup].append((i, ff))
                continue
            fk = fcu_of(a.key) or (fcu_of(ob.key) if ob is not None else None)
            if fk and (kind != "HYD" or fcu_of(a.key) != fcu_of(ob.key if ob else "")):
                ff = f if fcu_of(a.key) else dict(f, other_bbox=f["bbox"], other=a.key)
                fcu_groups[fk].append((i, ff))
                continue
            if kind == "S1" and s1_bwo_able(other) and a.cls in ("Pipe", "Pipe Fitting", "Pipe Accessory"):
                bwo_groups[other].append((i, f))
                continue
            rk = run_of(a.key)
            bk = bundle_of(rk)
            if kind == "HVAC" and bk and a.cls in ("Pipe", "Pipe Fitting", "Pipe Accessory"):
                hop_groups[(bk, other)].append((i, f))
                continue
            if a.cls == "Pipe Accessory" and "|V|" in a.key and kind != "S1":
                val_groups[a.key].append((i, f))
                continue
            if ob is not None and ob.cls == "Pipe Accessory" and "|V|" in ob.key:
                val_groups[ob.key].append((i, dict(f, other_bbox=f["bbox"], other=a.key)))
                continue
            self.unresolved(i, "manual coordination required (no automatic strategy for this element pair)")
        if bwo_groups:
            self.bwo(bwo_groups)
        done_b = set()
        for (bk, other), items in sorted(hop_groups.items()):
            if (bk, other) in done_b:
                continue
            why = self.try_hop([i for i, _ in items], bk, items[0][1])
            if why:
                for i, _ in items:
                    self.unresolved(i, why)
        for fk, items in sorted(fcu_groups.items()):
            items.sort(key=lambda x: -x[1]["other_bbox"][5] if x[1].get("other_bbox") else 0)
            why = self.try_fcu_shift([i for i, _ in items], fk, items[0][1])
            if why:
                for i, _ in items:
                    self.unresolved(i, why)
        for sk, items in sorted(sup_groups.items()):
            why = self.try_support_shift(items, sk)
            if why:
                for i, _ in items:
                    self.unresolved(i, why)
        for vk, items in sorted(val_groups.items()):
            why = self.try_valve_shift([i for i, _ in items], vk, items[0][1])
            if why:
                for i, _ in items:
                    self.unresolved(i, why)
        for i, f in enumerate(F):
            if i not in self.fstatus:
                self.unresolved(i, "no automatic correction for rule " + f["rule"])
        return self.d, self.actions, self.fstatus


# =============================================================================
# 14. SCENE: ROLL-BACK, COLLECTIONS, MATERIALS, PROPOSED OPENINGS, OBJECTS
# =============================================================================
COLL = OrderedDict([
    ("PLANT", "HYD_00_ROOF_PLANT"), ("ROOF", "HYD_01_ROOF_MAINS"), ("RISER", "HYD_02_RISERS"),
    ("ROOF_SUP", "HYD_03_ROOF_PLANT_SUPPORTS"), ("RISER_SUP", "HYD_04_RISER_SUPPORTS"),
    ("RESERVE", "HYD_70_RESERVED_ZONES_FUTURE_MEP"), ("REV0", "HYD_80_SUPERSEDED_REV0"),
    ("OPEN", "HYD_91_ISSUES_OPEN_REV0"), ("RESOLVED", "HYD_92_ISSUES_RESOLVED"),
    ("BWO", "HYD_93_BUILDERS_WORK_PROPOSED"), ("UNRESOLVED", "HYD_94_ISSUES_UNRESOLVED"),
    ("VIEW", "HYD_99_VIEWS"),
])
LEVEL_SUB = (("HTG", "HEATING"), ("CHW", "CHILLED_WATER"), ("FCU", "FAN_COILS"), ("SUP", "SUPPORTS"))
EXCLUDED_COLLS = ("REV0", "OPEN", "BWO")
TXT_ALL = tuple(TXT.values())


def find_lc(lc, name):
    if lc.collection.name == name:
        return lc
    for ch in lc.children:
        r = find_lc(ch, name)
        if r:
            return r
    return None


def coll_get(name, parent):
    c = bpy.data.collections.get(name)
    if c is None:
        c = bpy.data.collections.new(name)
    if c.name not in parent.children:
        parent.children.link(c)
    return c


def set_exclude(name, state):
    lc = find_lc(bpy.context.view_layer.layer_collection, name)
    if lc:
        lc.exclude = state


def rollback():
    """Remove a previous Stage 3 run completely (re-run safety). Nothing of
    Stage 1 / 2 / 2.1 is touched except removing the HBC_S3_BWO modifiers."""
    sc = bpy.context.scene
    found = False
    obs_ = {ob.name: ob for ob in bpy.data.objects if ob.get("HBC_Stage") == STAGE}
    root = bpy.data.collections.get(ROOT)
    if root:
        obs_.update({ob.name: ob for ob in root.all_objects})
    data = [ob.data for ob in obs_.values() if ob.data is not None]
    if obs_:
        bpy.data.batch_remove(list(obs_.values()))
        found = True
    for ob in bpy.data.objects:
        for md in [m for m in ob.modifiers if m.name.startswith(BWO_PREFIX)]:
            ob.modifiers.remove(md)
            found = True
    if root:
        for c in list(root.children_recursive) + [root]:
            bpy.data.collections.remove(c)
        found = True
    for name in TXT_ALL:
        t = bpy.data.texts.get(name)
        if t:
            bpy.data.texts.remove(t)
            found = True
    orphans = {d.name: d for d in data if d.users == 0}
    for store in (bpy.data.meshes, bpy.data.cameras):
        for d in store:
            if d.users == 0 and d.name.startswith(("HYD_", "CAM_HYD_")):
                orphans[d.name] = d
    if orphans:
        bpy.data.batch_remove(list(orphans.values()))
    mats = [m for m in bpy.data.materials if m.name.startswith("HYD_") and m.users == 0]
    if mats:
        bpy.data.batch_remove(mats)
    if "HBC_Stage3_prev_stage" in sc:
        sc["HBC_Stage"] = sc["HBC_Stage3_prev_stage"]
        cam = bpy.data.objects.get(sc.get("HBC_Stage3_prev_camera", ""))
        if cam:
            sc.camera = cam
    for k in [k for k in sc.keys() if k.startswith(("HBC_Stage3", "HBC_HYD_"))]:
        del sc[k]
    return found


def build_collections(site):
    sc = bpy.context.scene
    root = coll_get(ROOT, sc.collection)
    C = {}
    for k in ("PLANT", "ROOF", "RISER", "ROOF_SUP", "RISER_SUP"):
        C[k] = coll_get(COLL[k], root)
    for i in site.occ:
        code = site.code(i)
        lc = coll_get(f"HYD_{code}", root)
        for k, nm in LEVEL_SUB:
            C[(code, k)] = coll_get(f"HYD_{code}_{nm}", lc)
    for k in ("RESERVE", "REV0", "OPEN", "RESOLVED", "BWO", "UNRESOLVED", "VIEW"):
        C[k] = coll_get(COLL[k], root)
    return root, C


def srgb(r, g, b):
    def f(c):
        c /= 255.0
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
    return (f(r), f(g), f(b))


def make_material(name, rgb, rough=0.5, metal=0.0, spec=0.4, emit=0.0, alpha=1.0):
    """Same node set-up as the Stage 2 materials (Principled BSDF + viewport colour)."""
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
            try:
                setattr(m, attr, val)
            except (AttributeError, TypeError):
                pass
        try:
            m.use_backface_culling = False
        except AttributeError:
            pass
    return m


SYS_SRGB = {   # orange = heating, purple = chilled water (blue is ventilation, red is reserved for fire protection)
    "HWF": (238, 106, 18), "HWR": (247, 160, 78),
    "PHWF": (196, 70, 8), "PHWR": (222, 118, 44),
    "CHWF": (104, 40, 168), "CHWR": (156, 108, 212),
    "CHGF": (142, 52, 156), "CHGR": (192, 132, 202),
}
SYS_LABEL = {"HWF": "LTHW_Flow", "HWR": "LTHW_Return", "PHWF": "PrimaryHW_Flow", "PHWR": "PrimaryHW_Return",
             "CHWF": "CHW_Flow", "CHWR": "CHW_Return", "CHGF": "Glycol_Flow", "CHGR": "Glycol_Return"}


def build_materials():
    M = {}
    for s, c in SYS_SRGB.items():
        rgb = srgb(*c)
        dark = tuple(v * 0.62 for v in rgb)
        light = tuple(min(1.0, v * 0.86 + 0.14 * (1.0 if v > 0.02 else 0.02)) for v in rgb)
        M["P:" + s] = make_material(f"HYD_{SYS_LABEL[s]}_Pipe", dark, rough=0.38, metal=0.35)
        M["I:" + s] = make_material(f"HYD_{SYS_LABEL[s]}_Insulated", light if s.endswith("R") else rgb, rough=0.62)
    M["HANDLE"] = make_material("HYD_Valve_Handle", srgb(28, 30, 34), rough=0.5)
    M["ACT"] = make_material("HYD_Valve_Actuator", srgb(200, 204, 210), rough=0.45, metal=0.1)
    M["STEEL"] = make_material("HYD_Flange_Steel", srgb(120, 124, 130), rough=0.35, metal=0.7)
    M["EQ_BODY"] = make_material("HYD_Equipment_Casing", srgb(214, 217, 220), rough=0.42, metal=0.2)
    M["EQ_COIL"] = make_material("HYD_Equipment_Coil", srgb(88, 94, 102), rough=0.5, metal=0.4)
    M["EQ_PANEL"] = make_material("HYD_Equipment_Panel", srgb(236, 237, 238), rough=0.4)
    M["EQ_FAN"] = make_material("HYD_Equipment_Fan", srgb(40, 42, 46), rough=0.5, metal=0.3)
    M["EQ_FCU"] = make_material("HYD_FanCoil_Casing", srgb(226, 226, 222), rough=0.45, metal=0.15)
    M["EQ_DARK"] = make_material("HYD_FanCoil_Coil", srgb(70, 74, 80), rough=0.5, metal=0.3)
    M["EQ_GRILLE"] = make_material("HYD_FanCoil_Grille", srgb(170, 174, 178), rough=0.45, metal=0.2)
    M["SUP_STEEL"] = make_material("HYD_Support_Galvanised", srgb(150, 154, 158), rough=0.4, metal=0.6)
    M["SUP_DARK"] = make_material("HYD_Support_Rod_Clamp", srgb(70, 72, 76), rough=0.5, metal=0.5)
    M["RSV_FP"] = make_material("HYD_Reserve_FireProtection", srgb(214, 32, 32), rough=0.6, alpha=0.16)
    M["RSV_PLB"] = make_material("HYD_Reserve_Plumbing", srgb(0, 150, 150), rough=0.6, alpha=0.16)
    M["RSV_EL"] = make_material("HYD_Reserve_Electrical", srgb(238, 196, 0), rough=0.6, alpha=0.16)
    M["MK_OPEN"] = make_material("HYD_Issue_Open_Red", (1.0, 0.03, 0.02), rough=0.5, emit=2.5)
    M["MK_OK"] = make_material("HYD_Issue_Resolved_Green", (0.02, 0.85, 0.12), rough=0.5, emit=2.5)
    M["BWO"] = make_material("HYD_BuildersWork_Cutter", srgb(240, 170, 40), rough=0.6, alpha=0.3)
    M["REV0"] = make_material("HYD_Superseded_REV0", srgb(150, 150, 150), rough=0.6, alpha=0.35)
    return M


def make_mesh(name, geo):
    me = bpy.data.meshes.new(name)
    lt = [len(f) for f in geo.f]
    me.vertices.add(len(geo.v))
    me.loops.add(sum(lt))
    me.polygons.add(len(geo.f))
    me.vertices.foreach_set("co", [c for v in geo.v for c in v])
    me.loops.foreach_set("vertex_index", [i for f in geo.f for i in f])
    ls, acc = [], 0
    for n in lt:
        ls.append(acc)
        acc += n
    me.polygons.foreach_set("loop_start", ls)
    me.polygons.foreach_set("material_index", geo.m)
    me.polygons.foreach_set("use_smooth", geo.s)
    me.update(calc_edges=True)
    return me


def make_object(name, geo, mats, coll, props=None):
    me = make_mesh(name, geo)
    for m in mats:
        me.materials.append(m)
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    ob["HBC_Stage"] = STAGE
    for k, v in (props or {}).items():
        if v is not None:
            ob[k] = v
    return ob


def apply_bwo(design, obs, C, M):
    """Proposed builder's work: Boolean DIFFERENCE modifiers named HBC_S3_BWO_* on the
    Stage 1 objects with hidden cutter objects in HYD_93 (the Stage 1 mesh data is never
    edited; removing the modifier undoes the proposal). Obstacles are re-evaluated."""
    touched = set()
    for ob in bpy.data.objects:
        mds = [m for m in ob.modifiers if m.name.startswith(BWO_PREFIX)]
        for md in mds:
            ob.modifiers.remove(md)
        if mds:
            touched.add(ob.name)
    old = list(C["BWO"].objects)
    if old:
        meshes = [o.data for o in old]
        bpy.data.batch_remove(old)
        bpy.data.batch_remove([m for m in meshes if m.users == 0])
    cutters = []
    for n, (obj, boxes) in enumerate(sorted(design.bwo.items()), 1):
        host = bpy.data.objects.get(obj)
        if host is None:
            continue
        geo = Geo()
        for b in boxes:
            geo.box(b[0], b[3], b[1], b[4], b[2], b[5])
        cut = make_object(f"HYD_BWO_Cutter_{n:02d}", geo, [M["BWO"]], C["BWO"],
                          {"HYD_role": "builders_work_cutter", "HYD_host": obj, "HYD_openings": json.dumps(boxes)})
        cut.display_type = "WIRE"
        cut.hide_render = True
        md = host.modifiers.new(f"{BWO_PREFIX}_{n:02d}", "BOOLEAN")
        md.operation = "DIFFERENCE"
        md.solver = "EXACT"
        md.use_self = True
        md.object = cut
        touched.add(obj)
        cutters.append(cut.name)
    obs.refresh(sorted(touched))
    return cutters


# ----------------------------------------------------------------------------- revision loop
def revision_loop(site, obs, loads, C, M, log=print):
    design = Design()
    hist = []
    for rn in range(1, MAX_ROUNDS + 1):
        apply_bwo(design, obs, C, M)
        t0 = time.time()
        g = generate(site, design, obs, loads)
        v = Validator(g, obs)
        F = v.run_all()
        nd, actions, fstatus = Corrector(g, v, design, obs, rn).plan()
        last = (not actions) or rn == MAX_ROUNDS
        hist.append({"round": rn, "revision": f"REV{rn - 1}", "g": g, "v": v, "F": F, "design": design,
                     "actions": [] if last else actions, "fstatus": fstatus,
                     "pending_actions": actions if (last and actions) else [],
                     "seconds": round(time.time() - t0, 1)})
        log(f"[HYD] round {rn} REV{rn - 1}: {len(g.specs)} elements, findings {v.stats['by_rule']}, "
            f"actions {len(actions)}{' (round limit - not applied)' if last and actions else ''} "
            f"({time.time() - t0:.1f} s)")
        if last:
            break
        design = nd
    return hist


# ----------------------------------------------------------------------------- presentation order, IDs, objects
def lvl_rank(code):
    order = ["L01", "L02", "L03", "L04", "L05", "L06", "RF"]
    return order.index(code) if code in order else 9


def phase_key(sp):
    """Progressive creation order for the presentation: plant -> AHU coil connections ->
    roof mains and risers -> floors L01..L06 (network, then supports) -> reserved zones."""
    sup = 1 if sp.cls == "Pipe Support" else 0
    if sp.cls == "Coordination Zone":
        return (90, 0)
    if sp.loc == "PLANT":
        return (1, sup) if "|AHU" in sp.key else (0, sup)
    if sp.loc in ("ROOF", "RISER"):
        return (2, sup)
    if sp.loc == "FLOOR":
        return (10 + lvl_rank(sp.level), sup)
    return (50, sup)


PHASE_NAMES = {0: "Rooftop plant (chillers, boilers, heat exchangers, pumps, headers)",
               1: "AHU coil connections", 2: "Roof mains and vertical risers",
               90: "Reserved coordination zones (future plumbing, fire protection, electrical)"}


def ordered(g):
    return sorted(g.specs, key=lambda sp: (phase_key(sp), sp.draw))


def id_level(code):
    return "ALL" if "-" in str(code) else str(code)


def make_id(sp, n):
    return f"{sp.sys}-{sp.wing}-{id_level(sp.level)}-{n:05d}"


def obj_name(sp, eid):
    return "HYD_" + "".join(ch for ch in sp.typ.title() if ch.isalnum()) + "_" + eid


def geo_hash(geo):
    h = hashlib.sha1()
    h.update(repr([round(c, 4) for v in geo.v for c in v]).encode())
    h.update(repr((geo.f, geo.m)).encode())
    return h.hexdigest()


def cad_layer(sp):
    if sp.cls == "Pipe Support":
        return "M-HYD-HNGR"
    if sp.cls == "Coordination Zone":
        d = sp.extra.get("discipline", "")
        return "M-RSV-ZONE-" + ("FP" if "Fire" in d else ("PLB" if "Plumb" in d else "EL"))
    if sp.cls == "Mechanical Equipment" or sp.sys == "HEQ":
        return "M-HYD-EQPM"
    return SYSTEMS[sp.sys][3] + {"Pipe Fitting": "-FITT", "Pipe Accessory": "-VALV"}.get(sp.cls, "")


def plan_path(sp, bb):
    if sp.cls in ("Mechanical Equipment", "Coordination Zone") and sp.sys in ("HEQ", "RSV"):
        x0, y0, x1, y1 = bb[0], bb[1], bb[3], bb[4]
        return [[round(x0, 3), round(y0, 3)], [round(x1, 3), round(y0, 3)], [round(x1, 3), round(y1, 3)],
                [round(x0, 3), round(y1, 3)], [round(x0, 3), round(y0, 3)]]
    out = []
    for p in sp.path:
        q = [round(p[0], 3), round(p[1], 3)]
        if not out or abs(out[-1][0] - q[0]) > 1e-4 or abs(out[-1][1] - q[1]) > 1e-4:
            out.append(q)
    return out


def json_safe(d):
    out = {}
    for k, v in d.items():
        try:
            json.dumps(v)
            out[k] = v
        except TypeError:
            out[k] = str(v)
    return out


def coll_for(sp, C):
    c = sp.coll
    if isinstance(c, tuple):
        return C[c]
    return C[c]


def materialize(g, C, M, ids, order, rev0_info, rev_label):
    """One Blender object per element of the final revision."""
    total = len(order)
    recs, objs = [], {}
    for n, sp in enumerate(order):
        geo = Geo()
        sp.build(geo)
        if not geo.f:
            continue
        h = geo_hash(geo)
        eid = ids[sp.key]
        if sp.key in rev0_info:
            change = "unchanged" if rev0_info[sp.key]["hash"] == h else "modified"
        else:
            change = "added"
        rev = "REV0" if change == "unchanged" else rev_label
        name = obj_name(sp, eid)
        bb = bbox_of(geo.v)
        mats = [M[k] for k in sp.mats]
        ob = make_object(name, geo, mats, coll_for(sp, C))
        rec = element_record(g, sp, eid, ids, n + 1, total, rev, change, rev0_info.get(sp.key, {}).get("order"),
                             name, bb)
        for k, v in (("HYD_id", eid), ("HYD_key", sp.key), ("HYD_class", sp.cls), ("HYD_type", sp.typ),
                     ("HYD_system", sp.sys), ("HYD_level", sp.level), ("HYD_wing", sp.wing), ("HYD_network", sp.net),
                     ("HYD_size", sp.size), ("HYD_flow_ls", sp.flow), ("HYD_rev", rev), ("HYD_change", change),
                     ("HYD_draw_order", n + 1), ("HYD_draw_t", rec["draw_t"]), ("HYD_cad_layer", rec["cad_layer"]),
                     ("HYD_parent", rec["parent"]), ("BIM_Category", sp.cls)):
            if v is not None:
                ob[k] = v
        ob["HYD_Path"] = json.dumps(rec["path"])
        recs.append(rec)
        objs[sp.key] = ob
    return recs, objs


def element_record(g, sp, eid, ids, order_no, total, rev, change, rev0_order, obname, bb):
    rec = OrderedDict()
    rec["id"] = eid
    rec["draw_order"] = order_no
    rec["class"] = sp.cls
    rec["type"] = sp.typ
    rec["plan_symbol"] = sp.sym
    rec["system"] = sp.sys
    rec["system_name"] = SYSTEMS[sp.sys][0]
    rec["family"] = sp.fam if sp.fam in FLUID else None
    rec["level"] = sp.level
    rec["wing"] = sp.wing
    rec["network"] = sp.net
    rec["size"] = sp.size
    rec["dn"] = sp.dn
    rec["flow_ls"] = sp.flow
    rec["length_m"] = sp.length
    rec["velocity_ms"], rec["dp_Pa_m"] = None, None
    if sp.cls == "Pipe" and sp.flow and sp.dn:
        v, R = hydraulics(sp.flow, sp.dn, sp.fam)
        rec["velocity_ms"], rec["dp_Pa_m"] = round(v, 3), round(R, 1)
    rec["insulation_mm"] = (insul_mm(sp.fam, sp.dn, sp.extra.get("outdoor", False))
                            if sp.cls in ("Pipe", "Pipe Fitting") and sp.fam in FLUID and sp.dn else None)
    rec["parent"] = ids.get(sp.parent)
    rec["path"] = [rnd(p) for p in sp.path]
    rec["plan_path"] = plan_path(sp, bb)
    rec["z_range"] = [round(bb[2], 3), round(bb[5], 3)]
    rec["rev"] = rev
    rec["change"] = change
    rec["rev0_draw_order"] = rev0_order
    rec["supersedes"] = None
    rec["issues"] = []
    rec["object"] = obname
    rec["cad_layer"] = cad_layer(sp)
    rec["bbox"] = rnd(bb)
    rec["draw_t"] = round(order_no / total, 5)
    rec["phase"] = phase_key(sp)[0]
    rec["key"] = sp.key
    ex = {k: v for k, v in sp.extra.items() if k not in ("touch_eq", "touch_obj")}
    if sp.ports:
        ex["ports"] = [{"name": p["name"], "point": rnd(p["point"]), "dn": p["dn"], "system": p["sys"]} for p in sp.ports]
    rec["data"] = json_safe(ex)
    return rec


def build_superseded(g0, keys, M, C, ids):
    """REV0 geometry of every modified / removed element, merged per level and discipline,
    hidden in HYD_80 and excluded from clash detection (before-and-after geometry)."""
    groups = OrderedDict()
    for sp in ordered(g0):
        if sp.key not in keys:
            continue
        cat = ("SUP" if sp.cls == "Pipe Support" else "FCU" if sp.typ.startswith("Fan Coil") else
               "PLANT" if sp.loc == "PLANT" else "MAINS" if sp.loc in ("ROOF", "RISER") else
               ("HTG" if is_heating(sp.sys) else "CHW") if sp.sys in SYSTEMS and fam_of(sp.sys) in FLUID else "OTHER")
        groups.setdefault((sp.level if sp.loc == "FLOOR" else "RF", cat), []).append(sp)
    out = {}
    for (lvl, cat), sps in groups.items():
        geo = Geo()
        slots = []
        for sp in sps:
            gg = Geo()
            sp.build(gg)
            remap = []
            for mk in sp.mats:
                if mk not in slots:
                    slots.append(mk)
                remap.append(slots.index(mk))
            o = len(geo.v)
            geo.v.extend(gg.v)
            geo.f.extend(tuple(o + i for i in f) for f in gg.f)
            geo.m.extend(remap[m] for m in gg.m)
            geo.s.extend(gg.s)
        if not geo.f:
            continue
        name = f"HYD_REV0_Superseded_{lvl}_{cat}"
        ob = make_object(name, geo, [M[k] for k in slots], C["REV0"],
                         {"HYD_rev": "REV0", "HYD_role": "superseded", "HYD_elements": len(sps),
                          "HYD_element_ids": json.dumps([ids[sp.key] for sp in sps])})
        ob.hide_render = True
        for sp in sps:
            out[sp.key] = name
    return out


# ----------------------------------------------------------------------------- findings, issues, markers
def bucket(p, s=2.0):
    return tuple(int(math.floor(c / s)) for c in p)


def finding_identity(g, f):
    r, k = f["rule"], f["element"]
    if r in ("H1", "H2"):
        sp = g.by_key.get(k)
        return (r, run_of(k), sp.extra.get("section", 0) if sp else 0)
    if r == "H3":
        a = owner_group(g, k)
        b = owner_group(g, f["other"]) if f.get("other_kind") == "HYD" else f["other"]
        return (r,) + tuple(sorted((a, b)))
    if r == "H7":
        return (r, f.get("run") or run_of(k), bucket(f["point"]))
    if r == "H9":
        return (r, f.get("run"), f.get("need"))
    return (r, k)


def el_cat(cls, typ):
    if cls == "Pipe Support":
        return "supports"
    if typ.startswith("Fan Coil"):
        return "fan coil units"
    if cls == "Mechanical Equipment":
        return "plant equipment"
    return "pipework"


def other_cat(f, g):
    if f.get("other_kind") == "HYD":
        o = g.by_key.get(f["other"])
        return el_cat(o.cls, o.typ) if o else "hydronic"
    c = f.get("other_cat") or ""
    if f.get("other_kind") == "S1":
        u = f["other"].upper()
        return ("riser walls" if "RISER" in u else "parapet" if "PARAPET" in u else "stair enclosure" if "STAIR" in u
                else (c.lower() or "structure"))
    return (c or "ductwork").lower()


def issue_key(g, f):
    lvl = f.get("level") or "RF"
    if f["rule"] == "H3":
        subj = f"{el_cat(f.get('cls', ''), f.get('type', ''))} vs {other_cat(f, g)}"
    elif f["rule"] in ("H1", "H2", "H7"):
        subj = f.get("sys") and fam_of(f["sys"]) or "-"
    elif f["rule"] == "H9":
        subj = f.get("need", "-")
    else:
        subj = f.get("type", "-")
    return (f["rule"], lvl, f.get("wing") or "-", subj)


def finding_bbox(g, v, f):
    if f["rule"] == "H7" and f.get("run") in g.runs:
        r = g.runs[f["run"]]
        a, b = Validator.point_at(r, f["span"][0]), Validator.point_at(r, f["span"][1])
        ro = r_out(r["fam"], max(r["dns"]), True)
        return [min(a.x, b.x) - ro, min(a.y, b.y) - ro, min(a.z, b.z) - ro,
                max(a.x, b.x) + ro, max(a.y, b.y) + ro, max(a.z, b.z) + ro]
    if f["rule"] == "H3" and f.get("other_bbox"):
        bb, ob = f["bbox"], f["other_bbox"]
        ib = [max(bb[k], ob[k]) for k in range(3)] + [min(bb[k + 3], ob[k + 3]) for k in range(3)]
        if all(ib[k] <= ib[k + 3] + 1e-6 for k in range(3)):
            return [ib[k] - 0.02 for k in range(3)] + [ib[k + 3] + 0.02 for k in range(3)]
        return list(bb)
    gg = v.geo.get(f["element"])
    if gg:
        return list(gg[0])
    p = f.get("point") or [0, 0, 0]
    return [p[0] - 0.2, p[1] - 0.2, p[2] - 0.2, p[0] + 0.2, p[1] + 0.2, p[2] + 0.2]


def circle_2d(bb, level):
    return {"level": level, "cx": round((bb[0] + bb[3]) / 2, 3), "cy": round((bb[1] + bb[4]) / 2, 3),
            "r": round(0.5 * math.hypot(bb[3] - bb[0], bb[4] - bb[1]) + 0.25, 3)}


def outline(geo, bb, t):
    x0, y0, z0, x1, y1, z1 = bb
    h = t / 2
    for y in (y0, y1):
        for z in (z0, z1):
            geo.box(x0 - h, x1 + h, y - h, y + h, z - h, z + h)
    for x in (x0, x1):
        for z in (z0, z1):
            geo.box(x - h, x + h, y0 + h, y1 - h, z - h, z + h)
    for x in (x0, x1):
        for y in (y0, y1):
            geo.box(x - h, x + h, y - h, y + h, z0 + h, z1 - h)


def marker_object(name, boxes, mat, coll, props):
    geo = Geo()
    for bb in boxes:
        pad = 0.10
        b = [bb[0] - pad, bb[1] - pad, bb[2] - pad, bb[3] + pad, bb[4] + pad, bb[5] + pad]
        outline(geo, b, 0.05 if max(b[3] - b[0], b[4] - b[1]) > 3.0 else 0.03)
    ob = make_object(name, geo, [mat], coll, props)
    return ob.name


def process_findings(hist, ids, M, C):
    """Number REV0 findings, group them into issues, follow every finding through the
    revisions (resolved / resolved pending approval / unresolved / new) and build the
    red (open), green (resolved) and red (unresolved) marker objects."""
    order_rules = list(RULES)
    h0, hf = hist[0], hist[-1]
    g0, gf = h0["g"], hf["g"]
    id_sets = [{finding_identity(h["g"], f) for f in h["F"]} for h in hist]
    phase0 = {sp.key: (phase_key(sp), sp.draw) for sp in g0.specs}

    def sort_key(g, f):
        return (order_rules.index(f["rule"]), lvl_rank(f.get("level") or "RF"), {"W": 0, "E": 1}.get(f.get("wing"), 2),
                phase0.get(f["element"], ((99, 0), 0)), f["element"], str(f.get("other")))
    idx0 = sorted(range(len(h0["F"])), key=lambda i: sort_key(g0, h0["F"][i]))
    findings, issues = [], OrderedDict()
    ident_to_fids = defaultdict(list)
    action_of = {}
    for h in hist:                                 # action ids per identity (any round)
        for i, (aid, kind) in h["fstatus"].items():
            if aid:
                action_of.setdefault(finding_identity(h["g"], h["F"][i]), []).append((aid, kind))
    for n, i in enumerate(idx0):
        f = h0["F"][i]
        ident = finding_identity(g0, f)
        fid = f"S3-F-{n + 1:04d}"
        ik = issue_key(g0, f)
        if ik not in issues:
            issues[ik] = {"id": f"S3-ISS-{len(issues) + 1:03d}", "rule": f["rule"], "rule_name": RULES[f["rule"]]["name"],
                          "level": ik[1], "wing": ik[2], "subject": ik[3], "findings": [], "introduced": "REV0"}
        issues[ik]["findings"].append(fid)
        present = [ident in s for s in id_sets]
        last_present = max(j for j, p in enumerate(present) if p)
        acts = action_of.get(ident, [])
        if present[-1]:
            status, resolved_in = "UNRESOLVED", None
        else:
            resolved_in = hist[last_present + 1]["revision"]
            status = ("RESOLVED_PENDING_STRUCTURAL_APPROVAL" if any(k == "bwo" for _, k in acts) else "RESOLVED")
        bb = finding_bbox(g0, h0["v"], f)
        rec = OrderedDict(id=fid, issue=issues[ik]["id"], detect_order=n + 1, rule=f["rule"],
                          element=ids.get(f["element"], f["element"]), element_key=f["element"], type=f.get("type"),
                          level=f.get("level"), wing=f.get("wing"), network=f.get("network"), clash=f.get("clash"),
                          other=(ids.get(f["other"], f["other"]) if f.get("other") else None),
                          other_kind=f.get("other_kind"), measured=f.get("measured"), limit=f.get("limit"),
                          unit=f.get("unit"), detail=f.get("detail") or f.get("need"), point=f.get("point"),
                          bbox=rnd(bb), circle_rev0=circle_2d(bb, f.get("level") or "RF"), status=status,
                          detected_in="REV0", resolved_in=resolved_in, actions=sorted({a for a, _ in acts}),
                          note=None, marker_rev0=None, marker_final=None)
        findings.append(rec)
        ident_to_fids[ident].append(fid)
    by_id = {r["id"]: r for r in findings}
    ident_new = defaultdict(list)
    new_n = len(findings)
    # findings introduced by corrections in an intermediate revision and corrected later
    for hi in range(1, len(hist) - 1):
        h = hist[hi]
        g = h["g"]
        for i in sorted(range(len(h["F"])), key=lambda j: sort_key(g, h["F"][j])):
            f = h["F"][i]
            ident = finding_identity(g, f)
            if ident in ident_to_fids or ident in ident_new:
                continue
            present = [ident in s for s in id_sets]
            if present[-1]:
                continue                                  # still present at the end: final pass below
            last_present = max(j for j, p in enumerate(present) if p)
            acts = action_of.get(ident, [])
            new_n += 1
            fid = f"S3-F-{new_n:04d}"
            ik = issue_key(g, f) + (h["revision"],)
            if ik not in issues:
                issues[ik] = {"id": f"S3-ISS-{len(issues) + 1:03d}", "rule": f["rule"],
                              "rule_name": RULES[f["rule"]]["name"], "level": ik[1], "wing": ik[2], "subject": ik[3],
                              "findings": [], "introduced": h["revision"]}
            issues[ik]["findings"].append(fid)
            bb = finding_bbox(g, h["v"], f)
            rec = OrderedDict(id=fid, issue=issues[ik]["id"], detect_order=new_n, rule=f["rule"],
                              element=ids.get(f["element"], f["element"]), element_key=f["element"], type=f.get("type"),
                              level=f.get("level"), wing=f.get("wing"), network=f.get("network"), clash=f.get("clash"),
                              other=(ids.get(f["other"], f["other"]) if f.get("other") else None),
                              other_kind=f.get("other_kind"), measured=f.get("measured"), limit=f.get("limit"),
                              unit=f.get("unit"), detail=f.get("detail") or f.get("need"), point=f.get("point"),
                              bbox=rnd(bb), circle_rev0=None,
                              circle_detected=circle_2d(bb, f.get("level") or "RF"),
                              status=("RESOLVED_PENDING_STRUCTURAL_APPROVAL" if any(k == "bwo" for _, k in acts)
                                      else "RESOLVED"),
                              detected_in=h["revision"], resolved_in=hist[last_present + 1]["revision"],
                              actions=sorted({a for a, _ in acts}), note="introduced by a correction of the previous "
                                                                         "round and corrected automatically",
                              marker_rev0=None, marker_final=None)
            findings.append(rec)
            by_id[fid] = rec
            ident_new[ident].append(fid)
    # final-revision findings: matched to an earlier finding or new
    final_recs = []
    for i, f in enumerate(hf["F"]):
        ident = finding_identity(gf, f)
        note = hf["fstatus"].get(i, (None, ""))[1]
        if hf["pending_actions"] and hf["fstatus"].get(i, (None,))[0]:
            note = "automatic correction available but the round limit was reached: " + note
        bb = finding_bbox(gf, hf["v"], f)
        if ident in ident_to_fids or ident in ident_new:
            for fid in (ident_to_fids.get(ident) or ident_new[ident]):
                r = by_id[fid]
                r["note"] = note
                r["measured_final"] = f.get("measured")
                r["point_final"] = f.get("point")
                r["element_final"] = ids.get(f["element"], f["element"])
                r["bbox_final"] = rnd(bb)
                r["circle_final"] = circle_2d(bb, f.get("level") or "RF")
            final_recs.append(((ident_to_fids.get(ident) or ident_new[ident])[0], f, bb))
            continue
        first = next(j for j, s in enumerate(id_sets) if ident in s)
        new_n += 1
        fid = f"S3-F-{new_n:04d}"
        ik = issue_key(gf, f) + (hist[first]["revision"],)
        if ik not in issues:
            issues[ik] = {"id": f"S3-ISS-{len(issues) + 1:03d}", "rule": f["rule"], "rule_name": RULES[f["rule"]]["name"],
                          "level": ik[1], "wing": ik[2], "subject": ik[3], "findings": [],
                          "introduced": hist[first]["revision"]}
        issues[ik]["findings"].append(fid)
        rec = OrderedDict(id=fid, issue=issues[ik]["id"], detect_order=new_n, rule=f["rule"],
                          element=ids.get(f["element"], f["element"]), element_key=f["element"], type=f.get("type"),
                          level=f.get("level"), wing=f.get("wing"), network=f.get("network"), clash=f.get("clash"),
                          other=(ids.get(f["other"], f["other"]) if f.get("other") else None),
                          other_kind=f.get("other_kind"), measured=f.get("measured"), limit=f.get("limit"),
                          unit=f.get("unit"), detail=f.get("detail") or f.get("need"), point=f.get("point"),
                          bbox=rnd(bb), circle_rev0=None, status="UNRESOLVED", detected_in=hist[first]["revision"],
                          resolved_in=None, actions=[], note=note, marker_rev0=None, marker_final=None,
                          bbox_final=rnd(bb), circle_final=circle_2d(bb, f.get("level") or "RF"))
        findings.append(rec)
        by_id[fid] = rec
        ident_new[ident].append(fid)
        final_recs.append((fid, f, bb))
    # issue summaries and markers
    out = []
    for ik, iss in issues.items():
        fs = [by_id[x] for x in iss["findings"]]
        st = [r["status"] for r in fs]
        iss["status"] = ("UNRESOLVED" if "UNRESOLVED" in st else
                         "RESOLVED_PENDING_STRUCTURAL_APPROVAL" if "RESOLVED_PENDING_STRUCTURAL_APPROVAL" in st else "RESOLVED")
        iss["counts"] = {s: st.count(s) for s in sorted(set(st))}
        vals = [r["measured"] for r in fs if isinstance(r["measured"], (int, float))]
        vf = [r["measured_final"] for r in fs if r["status"] == "UNRESOLVED" and
              isinstance(r.get("measured_final"), (int, float))]
        iss["worst_measured_final"] = (min(vf) if iss["rule"] == "H3" else max(vf)) if vf else None
        iss["worst_measured"] = (min(vals) if iss["rule"] == "H3" else max(vals)) if vals else None
        iss["limit"], iss["unit"] = fs[0]["limit"], fs[0]["unit"]
        iss["title"] = f"{iss['level']} {iss['wing']}: {len(fs)} x {iss['rule_name']} - {iss['subject']}"
        props = {"HYD_issue": iss["id"], "HYD_rule": iss["rule"], "HYD_level": iss["level"], "HYD_status": iss["status"]}
        r0 = [r for r in fs if r["detected_in"] == iss["introduced"]]
        if r0:
            nm = marker_object(f"HYD_ISSUE_{iss['id']}_OPEN", [r["bbox"] for r in r0], M["MK_OPEN"], C["OPEN"],
                               dict(props, HYD_marker="open_" + iss["introduced"].lower(),
                                    HYD_detected_in=iss["introduced"]))
            iss["marker_open"] = nm
            for r in r0:
                r["marker_rev0"] = nm
        res = [r for r in fs if r["status"].startswith("RESOLVED")]
        if res:
            nm = marker_object(f"HYD_ISSUE_{iss['id']}_RESOLVED", [r["bbox"] for r in res], M["MK_OK"], C["RESOLVED"],
                               dict(props, HYD_marker="resolved"))
            iss["marker_resolved"] = nm
            for r in res:
                r["marker_final"] = nm
        un = [r for r in fs if r["status"] == "UNRESOLVED"]
        if un:
            nm = marker_object(f"HYD_ISSUE_{iss['id']}_UNRESOLVED", [r.get("bbox_final") or r["bbox"] for r in un],
                               M["MK_OPEN"], C["UNRESOLVED"], dict(props, HYD_marker="unresolved"))
            iss["marker_unresolved"] = nm
            for r in un:
                r["marker_final"] = nm
        out.append(iss)
    ident_fids = dict(ident_to_fids)
    ident_fids.update(ident_new)
    return findings, out, ident_fids


# =============================================================================
# 15. QUANTITIES, HYDRAULIC SUMMARY, REPORTS
# =============================================================================
DISCLAIMER = ("AI-assisted engineering demonstration model - NOT for construction. Loads, sizes, pressure "
              "losses and support details are preliminary and must be verified by a qualified building "
              "services engineer; proposed openings require structural approval.")
ASSUMED_DP = {"chiller_evaporator_kPa": 45.0, "boiler_module_kPa": 25.0, "phe_primary_kPa": 40.0,
              "fcu_coil_water_L": 3.0, "ahu_coil_water_L": 60.0, "phe_water_L": 20.0}
EXPANSION = {"CHW": 0.006, "LTHW": 0.017, "CHG": 0.015, "PHW": 0.029}   # volumetric expansion over the range


def r2(x):
    return round(x, 2)


def chain_dp(g, key):
    """Pipe friction (Pa) and length from an element back to its plant root."""
    tot, L, k, seen = 0.0, 0.0, key, set()
    while k and k not in seen:
        seen.add(k)
        sp = g.by_key.get(k)
        if sp is None:
            break
        if sp.cls == "Pipe" and sp.flow and sp.dn:
            tot += hydraulics(sp.flow, sp.dn, sp.fam)[1] * sp.length
            L += sp.length
        k = sp.parent
    return tot, L


def hydraulic_summary(g):
    tp = BASIS["terminal_pressure_drops_kPa"]
    out = {"secondary": [], "primary": [], "basis": "index circuit = largest pipe friction (flow + return) from the "
           "heat exchanger to a terminal x 1.35 (fittings and valves) + terminal coil + PICV + heat exchanger "
           "secondary + air/dirt separator + strainer", "assumed_component_dp": ASSUMED_DP}
    for w in ("W", "E"):
        for fam, sF, sR, coil, ahu_coil in (("CHW", "CHWF", "CHWR", tp["fan_coil_coil"], tp["ahu_coil_chw"]),
                                            ("LTHW", "HWF", "HWR", tp["fan_coil_coil"], tp["ahu_coil_lthw"])):
            best = None
            for fk in g.fcus:
                if WING[fk.split("|")[0]] != w:
                    continue
                rf, rr = g.runs.get(f"{fk}|{sF}"), g.runs.get(f"{fk}|{sR}")
                if not rf or not rr:
                    continue
                pf, lf = chain_dp(g, rf["last_key"])
                pr, lr = chain_dp(g, rr["last_key"])
                tot = (pf + pr) / 1000.0 * 1.35 + coil + tp["picv_min"]
                if best is None or tot > best[0]:
                    best = (tot, fk, (pf + pr) / 1000.0, lf + lr, coil)
            ra, rb = g.runs.get(f"{w}|{sF}|AHU"), g.runs.get(f"{w}|{sR}|AHU")
            if ra and rb:
                pf, lf = chain_dp(g, ra["last_key"])
                pr, lr = chain_dp(g, rb["last_key"])
                tot = (pf + pr) / 1000.0 * 1.35 + ahu_coil + tp["picv_min"]
                if best is None or tot > best[0]:
                    best = (tot, f"AHU-{w} {fam} coil", (pf + pr) / 1000.0, lf + lr, ahu_coil)
            plant = tp["phe_secondary"] + tp["air_separator"] + tp["strainer"]
            q = g.plant_q[w][fam]
            head = best[0] + plant
            out["secondary"].append({"circuit": f"{fam} secondary {w}-wing", "flow_ls": r2(q),
                                     "index_terminal": best[1], "index_route_length_m": r2(best[3]),
                                     "pipe_friction_kPa": r2(best[2]), "fittings_allowance_kPa": r2(best[2] * 0.35),
                                     "terminal_and_picv_kPa": r2(best[4] + tp["picv_min"]), "plant_side_kPa": plant,
                                     "pump_head_kPa": r2(head), "pump_head_m": r2(head / 9.81),
                                     "hydraulic_power_kW": r2(q * head / 1000.0),
                                     "pump_shaft_power_kW_at_eta_0.6": r2(q * head / 1000.0 / 0.6)})
        for fam, comp in (("CHG", ASSUMED_DP["chiller_evaporator_kPa"]), ("PHW", ASSUMED_DP["boiler_module_kPa"])):
            fr = sum(hydraulics(sp.flow, sp.dn, sp.fam)[1] * sp.length for sp in g.specs
                     if sp.cls == "Pipe" and sp.wing == w and sp.fam == fam and sp.loc == "PLANT" and sp.flow)
            head = fr / 1000.0 * 1.35 + comp + ASSUMED_DP["phe_primary_kPa"] + tp["strainer"]
            q = g.plant_q[w][fam]
            out["primary"].append({"circuit": f"{fam} primary {w}-wing", "flow_ls": r2(q), "pipe_friction_kPa": r2(fr / 1000),
                                   "component_kPa": r2(comp + ASSUMED_DP["phe_primary_kPa"] + tp["strainer"]),
                                   "pump_head_kPa": r2(head), "pump_head_m": r2(head / 9.81),
                                   "hydraulic_power_kW": r2(q * head / 1000.0)})
    return out


def compute_quantities(g, loads, ids, revision):
    pipes = [sp for sp in g.specs if sp.cls == "Pipe"]
    by_sys, by_dn, by_lvl = defaultdict(float), defaultdict(float), defaultdict(float)
    by_sys_dn = defaultdict(lambda: defaultdict(float))
    by_loc = defaultdict(float)
    for sp in pipes:
        by_sys[sp.sys] += sp.length
        by_dn[fmt_dn(sp.dn)] += sp.length
        by_lvl[sp.level] += sp.length
        by_sys_dn[sp.sys][fmt_dn(sp.dn)] += sp.length
        by_loc["outdoor (roof)" if sp.extra.get("outdoor") else "indoor"] += sp.length
    fam_len = defaultdict(float)
    for s, L in by_sys.items():
        fam_len["heating (LTHW + primary)" if is_heating(s) else "chilled water (CHW + glycol)"] += L
    fit = defaultdict(lambda: defaultdict(int))
    acc = defaultdict(lambda: defaultdict(int))
    for sp in g.specs:
        if sp.cls == "Pipe Fitting":
            fit[sp.typ][sp.size] += 1
        elif sp.cls == "Pipe Accessory" or (sp.typ in VALVE_INFO and "|V|" in sp.key):
            acc[sp.typ][fmt_dn(sp.dn) if sp.dn else sp.size] += 1
    ins = defaultdict(lambda: [0.0, 0.0])
    for sp in g.specs:
        if sp.cls in ("Pipe", "Pipe Fitting") and sp.fam in FLUID and sp.dn:
            o = sp.extra.get("outdoor", False)
            t = insul_mm(sp.fam, sp.dn, o)
            k = (sp.fam, t, "outdoor" if o else "indoor")
            ins[k][0] += sp.length
            ins[k][1] += 2 * math.pi * r_out(sp.fam, sp.dn, o) * sp.length
    sups = [sp for sp in g.specs if sp.cls == "Pipe Support"]
    sup_type, sup_lvl = defaultdict(int), defaultdict(int)
    rods = 0
    for sp in sups:
        sup_type[sp.typ] += 1
        sup_lvl[sp.level] += 1
        rods += (2 if sp.typ.startswith("Trapeze") else 4 if sp.typ.startswith("Clevis") else 0)
    eq = []
    for k in g.equipment:
        sp = g.by_key[k]
        if sp.typ.startswith("Fan Coil"):
            continue
        eq.append(OrderedDict(id=ids.get(k), key=k, tag=sp.extra.get("tag"), type=sp.typ, size=sp.size, wing=sp.wing,
                              level=sp.level, data=json_safe({a: b for a, b in sp.extra.items()
                                                              if a not in ("tag", "touch_eq", "touch_obj", "outdoor")})))
    for sp in g.specs:
        if sp.typ in ("Pump (Twin-Head Inline)", "Air & Dirt Separator"):
            eq.append(OrderedDict(id=ids.get(sp.key), key=sp.key, tag=sp.extra.get("tag"), type=sp.typ, size=sp.size,
                                  wing=sp.wing, level=sp.level, data=json_safe({"flow_ls": sp.flow, "network": sp.net,
                                                                                 **{a: b for a, b in sp.extra.items()
                                                                                    if a not in ("outdoor",)}})))
    fcu_models = defaultdict(int)
    fc = [loads["fcu"][(k.split("|")[0], next(i for i in g.site.occ if g.site.code(i) == k.split("|")[1]),
                        k.split("|")[2][4:])] for k in g.fcus]
    for ld in fc:
        fcu_models[ld["model"]] += 1
    per_level = defaultdict(lambda: {"fcu_cooling_kW": 0.0, "fcu_heating_kW": 0.0, "fcus": 0})
    for (q, i, n), ld in loads["fcu"].items():
        p = per_level[g.site.code(i)]
        p["fcu_cooling_kW"] += ld["cooling_total_kW"]
        p["fcu_heating_kW"] += ld["heating_kW"]
        p["fcus"] += 1
    vel = defaultdict(lambda: {"pipes": 0, "max_velocity_ms": 0.0, "max_gradient_Pa_m": 0.0, "limit_ms": 0.0})
    for sp in pipes:
        if sp.flow and sp.flow > 0:
            v, R = hydraulics(sp.flow, sp.dn, sp.fam)
            e = vel[fmt_dn(sp.dn)]
            e["pipes"] += 1
            e["max_velocity_ms"] = max(e["max_velocity_ms"], round(v, 3))
            e["max_gradient_Pa_m"] = max(e["max_gradient_Pa_m"], round(R, 1))
            e["limit_ms"] = v_limit(sp.dn)
    water = defaultdict(float)
    for sp in pipes:
        water[(sp.wing, sp.fam)] += math.pi / 4 * pipe_id(sp.dn) ** 2 * sp.length * 1000.0
    nfcu = defaultdict(int)
    for k in g.fcus:
        nfcu[WING[k.split("|")[0]]] += 1
    wc = []
    for (w, fam), V in sorted(water.items()):
        extra = (nfcu[w] * ASSUMED_DP["fcu_coil_water_L"] + ASSUMED_DP["ahu_coil_water_L"] + ASSUMED_DP["phe_water_L"]
                 if fam in ("CHW", "LTHW") else ASSUMED_DP["phe_water_L"] * 2)
        tot = V + extra
        need = tot * EXPANSION[fam] / 0.5 * 1.1
        ev = g.by_key.get(f"{w}|EQ|EV-{fam}")
        wc.append({"wing": w, "circuit": fam, "pipe_content_L": round(V, 1), "equipment_content_L": round(extra, 1),
                   "system_content_L": round(tot, 1), "expansion_vessel_required_L": round(need, 1),
                   "expansion_vessel_modelled_L": ev.extra.get("nominal_volume_L") if ev else None,
                   "check": ("OK" if ev and ev.extra.get("nominal_volume_L", 0) >= need else "REVIEW")})
    bwo = [{"object": k, "openings": v, "status": "PROPOSED - requires structural approval"}
           for k, v in sorted(g.d.bwo.items())]
    Q = OrderedDict()
    Q["project"] = "HORIZON BUSINESS CENTER"
    Q["stage"] = 3
    Q["title"] = "Heating and cooling (hydronic) quantities"
    Q["revision"] = revision
    Q["units"] = "metres, L/s, kW, kPa"
    Q["disclaimer"] = DISCLAIMER
    Q["summary"] = OrderedDict(
        elements=len(g.specs), pipes=len(pipes), pipe_length_m=r2(sum(by_sys.values())),
        heating_pipe_length_m=r2(fam_len["heating (LTHW + primary)"]),
        chilled_water_pipe_length_m=r2(fam_len["chilled water (CHW + glycol)"]),
        fittings=sum(sum(v.values()) for v in fit.values()),
        valves_and_accessories=sum(sum(v.values()) for v in acc.values()),
        fan_coil_units=len(g.fcus), plant_equipment=len(eq), supports=len(sups), hanger_rods=rods,
        insulation_area_m2=r2(sum(v[1] for v in ins.values())), reserved_zones=len(g.reserve),
        proposed_openings=sum(len(v) for v in g.d.bwo.values()))
    Q["pipe_length_m"] = OrderedDict(
        by_system={s: r2(v) for s, v in sorted(by_sys.items())},
        by_family={k: r2(v) for k, v in sorted(fam_len.items())},
        by_dn={k: r2(by_dn[k]) for k in sorted(by_dn, key=lambda x: int(x[2:]))},
        by_level={k: r2(v) for k, v in sorted(by_lvl.items(), key=lambda x: lvl_rank(x[0]))},
        by_location={k: r2(v) for k, v in sorted(by_loc.items())},
        by_system_and_dn={s: {k: r2(d[k]) for k in sorted(d, key=lambda x: int(x[2:]))} for s, d in sorted(by_sys_dn.items())})
    Q["fittings"] = {t: dict(sorted(v.items())) for t, v in sorted(fit.items())}
    Q["valves_and_accessories"] = {t: dict(sorted(v.items())) for t, v in sorted(acc.items())}
    Q["insulation"] = [{"family": k[0], "thickness_mm": k[1], "location": k[2], "length_m": r2(v[0]),
                        "outer_area_m2": r2(v[1])} for k, v in sorted(ins.items())]
    Q["supports"] = {"by_type": dict(sorted(sup_type.items())),
                     "by_level": dict(sorted(sup_lvl.items(), key=lambda x: lvl_rank(x[0]))),
                     "hanger_rods": rods, "spacing_rule": g.d.sup_rule}
    Q["equipment_schedule"] = eq
    Q["fan_coil_units"] = {"count": len(g.fcus), "by_model": dict(sorted(fcu_models.items())),
                           "models": {m: {"cooling_kW_max": c, "length_m": L} for c, m, L in FCU_SIZES},
                           "total_cooling_kW": r2(sum(x["cooling_total_kW"] for x in fc)),
                           "total_heating_kW": r2(sum(x["heating_kW"] for x in fc))}
    Q["loads"] = {"plant_by_wing": loads["plant"], "ahu_coils": loads["ahu"],
                  "fcu_by_level": {k: {a: (r2(b) if isinstance(b, float) else b) for a, b in v.items()}
                                   for k, v in sorted(per_level.items(), key=lambda x: lvl_rank(x[0]))}}
    Q["hydraulics"] = hydraulic_summary(g)
    Q["velocity_by_dn"] = {k: vel[k] for k in sorted(vel, key=lambda x: int(x[2:]))}
    Q["water_content_and_expansion"] = wc
    Q["builders_work"] = bwo
    Q["reserved_zones"] = [{"id": ids.get(k), "zone": g.by_key[k].extra["zone"], "discipline": g.by_key[k].extra["discipline"],
                            "level": g.by_key[k].level, "wing": g.by_key[k].wing, "box": g.by_key[k].extra["box"]}
                           for k in g.reserve]
    return Q


def write_text(name, body):
    t = bpy.data.texts.get(name) or bpy.data.texts.new(name)
    t.from_string(body)


def elements_json(meta):
    """Readable JSON: header keys indented, one element per line (Stage 2 layout)."""
    head = {k: v for k, v in meta.items() if k != "elements"}
    txt = json.dumps(head, indent=1)[:-2]
    rows = ",\n  ".join(json.dumps(e, separators=(",", ":")) for e in meta["elements"])
    return txt + ',\n "elements": [\n  ' + rows + "\n ]\n}\n"


def elements_meta(recs, g, revision):
    nets = defaultdict(list)
    phases = OrderedDict()
    for r in recs:
        nets[r["network"]].append(r["id"])
        ph = r["phase"]
        nm = PHASE_NAMES.get(ph) or (f"Level {['L01', 'L02', 'L03', 'L04', 'L05', 'L06', 'RF'][ph - 10]} distribution, "
                                     f"fan coil units and supports" if 10 <= ph < 17 else "other")
        p = phases.setdefault(ph, {"phase": ph, "name": nm, "first_draw_order": r["draw_order"], "elements": 0})
        p["elements"] += 1
        p["last_draw_order"] = r["draw_order"]
        p["draw_t"] = [round((p["first_draw_order"] - 1) / len(recs), 5), r["draw_t"]]
    return OrderedDict([
        ("project", "HORIZON BUSINESS CENTER"), ("stage", 3), ("revision", revision),
        ("title", "Heating and cooling (hydronic) elements"), ("units", "metres"),
        ("coordinates", "Blender world = project coordinates (grid 1/A at origin)"), ("disclaimer", DISCLAIMER),
        ("id_format", "{SYSTEM}-{WING}-{LEVEL}-{sequence:05d}; sequence = first-pass (REV0) presentation order, "
                      "elements added by corrections continue the sequence; stable on re-run"),
        ("systems", {k: {"name": v[0], "family": v[1], "cad_layer": v[3]} for k, v in SYSTEMS.items()}),
        ("colours", {"heating": "orange (flow strong, return light)", "chilled_water": "purple (flow strong, return light)",
                     "glycol_primary": "violet-magenta", "ventilation": "blue (Stage 2, unchanged)",
                     "fire_protection": "red (reserved for future stage)"}),
        ("draw_order_note", "draw_order = progressive creation order for the presentation (plant, AHU coil "
                            "connections, roof mains and risers, then each floor L01..L06: distribution, fan coil "
                            "units, supports; reserved zones last); draw_t = draw_order / total; parent = upstream "
                            "element towards the plant; path = 3D centre line / insertion points; plan_path = 2D CAD "
                            "projection (plan) of the element; z_range for sections / elevations"),
        ("phases", list(phases.values())),
        ("plan_symbols", sorted({r["plan_symbol"] for r in recs})),
        ("cad_layers", sorted({r["cad_layer"] for r in recs})),
        ("networks", {k: v for k, v in sorted(nets.items())}),
        ("elements", recs)])


def rounds_table(hist):
    out = []
    for h in hist:
        out.append(OrderedDict(round=h["round"], revision=h["revision"], elements=len(h["g"].specs),
                               findings_total=len(h["F"]), findings_by_rule=h["v"].stats["by_rule"],
                               clash_pairs_tested=h["v"].stats.get("clash_pairs_tested"),
                               actions=len(h["actions"]),
                               actions_by_kind=dict(sorted(defaultdict(int, {k: sum(1 for a in h["actions"] if a["kind"] == k)
                                                                              for k in {a["kind"] for a in h["actions"]}}).items())),
                               seconds=h["seconds"]))
    return out


def all_actions(hist, ids, ident_fids):
    """Every correction action of every round. Findings are referenced by their S3-F IDs when
    they are REV0 findings or persist to the final revision; transient findings of an
    intermediate revision (found and corrected between rounds) are referenced as
    R<round>:<rule>:<element id>."""
    out = []
    for h in hist:
        F = h["F"]
        for a in list(h["actions"]) + list(h["pending_actions"]):
            refs = []
            for i in a["findings"]:
                f = F[i]
                fids = ident_fids.get(finding_identity(h["g"], f))
                refs.extend(fids if fids else [f"R{h['round']}:{f['rule']}:{ids.get(f['element'], f['element'])}"])
            out.append(OrderedDict(id=a["id"], round=a["round"], detected_in=h["revision"],
                                   applied_in=None if a in h["pending_actions"] else f"REV{a['round']}",
                                   kind=a["kind"], title=a["title"], parameters=json_safe(a["parameters"]),
                                   findings=sorted(set(refs)), requires_structural_approval=a["kind"] == "bwo"))
    return out


def R_MEAS(f):
    return f.get("measured_final") if f.get("measured_final") is not None else f["measured"]


def report_text(R):
    L = []
    w = L.append
    bar = "=" * 96
    w(bar)
    w(" HORIZON BUSINESS CENTER - STAGE 3 - HEATING AND COOLING - VALIDATION REPORT")
    w(bar)
    w(" " + DISCLAIMER)
    w(f" Script {R['script']} | Blender {R['blender']} | run {R['run_seconds']} s | final revision {R['final_revision']}")
    w("")
    w("1. DESIGN CONCEPT")
    doc = globals().get("__doc__") or ""
    for ln in (doc.split("Concept\n-------\n")[1] if "Concept\n-------\n" in doc else "").strip().splitlines():
        w("   " + ln.rstrip())
    w("")
    w("2. ASSUMPTIONS (preliminary load calculation basis)")
    for k, v in BASIS.items():
        w(f"   - {k}: {json.dumps(v) if not isinstance(v, str) else v}")
    w(f"   - assumed component pressure drops / water contents: {json.dumps(ASSUMED_DP)}")
    w("")
    w("3. LOADS AND PLANT (per wing)")
    for wing, p in R["Q"]["loads"]["plant_by_wing"].items():
        w(f"   {wing}-wing: FCU cooling {p['fcu_cooling_kW']} kW / heating {p['fcu_heating_kW']} kW ({p['fcu_count']} FCUs); "
          f"AHU coils cooling {p['ahu_cooling_kW']} kW / heating {p['ahu_heating_kW']} kW")
        w(f"           design cooling {p['design_cooling_kW']} kW -> chiller {p['chiller_nominal_kW']:.0f} kW; design heating "
          f"{p['design_heating_kW']} kW -> boilers {p['boiler_modules']} x {p['boiler_module_kW']:.0f} kW")
    w("   FCU loads by level: " + ", ".join(f"{k} {v['fcu_cooling_kW']}/{v['fcu_heating_kW']} kW"
                                            for k, v in R["Q"]["loads"]["fcu_by_level"].items()) + " (cooling/heating)")
    w("")
    w("4. PIPE SIZING AND HYDRAULICS (final revision)")
    w(f"   Sizing: REV0 first pass on a {GRADIENT_LIMIT:.0f} Pa/m gradient; corrected sections = smallest DN meeting H1 and H2.")
    for k, v in R["Q"]["velocity_by_dn"].items():
        w(f"   {k:>6}: {v['pipes']:5d} pipes, max v {v['max_velocity_ms']:.2f} m/s (limit {v['limit_ms']}), "
          f"max R {v['max_gradient_Pa_m']:.0f} Pa/m")
    for c in R["Q"]["hydraulics"]["secondary"] + R["Q"]["hydraulics"]["primary"]:
        w(f"   {c['circuit']:<26} flow {c['flow_ls']:7.2f} L/s  pump head {c['pump_head_kPa']:6.1f} kPa "
          f"({c['pump_head_m']:.1f} m)" + (f"  index: {c['index_terminal']} ({c['index_route_length_m']} m)"
                                           if "index_terminal" in c else ""))
    w("   Water content / expansion: " + "; ".join(f"{x['wing']}-{x['circuit']} {x['system_content_L']:.0f} L -> EV "
                                                   f"{x['expansion_vessel_required_L']:.0f} L req. / {x['expansion_vessel_modelled_L']} L "
                                                   f"modelled ({x['check']})" for x in R["Q"]["water_content_and_expansion"]))
    w("")
    w("5. VALIDATION RULES (criteria are never relaxed between rounds)")
    for k, v in RULES.items():
        w(f"   {k} {v['name']}: {v['criterion']}  [{v['basis']}]")
    w("")
    w("6. VALIDATION ROUNDS")
    w("   round  revision  elements  findings   " + "  ".join(f"{r:>4}" for r in RULES) + "   actions  pairs")
    for r in R["rounds"]:
        w(f"   {r['round']:5d}  {r['revision']:>8}  {r['elements']:8d}  {r['findings_total']:8d}   "
          + "  ".join(f"{r['findings_by_rule'][k]:4d}" for k in RULES) + f"   {r['actions']:7d}  {r['clash_pairs_tested']}")
    w("   Actions by round: " + "; ".join(f"R{r['round']} {r['actions_by_kind']}" for r in R["rounds"] if r["actions"]))
    w("")
    c = R["counters"]
    w("7. RESULT")
    w(f"   REV0 (first pass): {c['findings_rev0']} findings in {c['issues_rev0']} issues -> resolved {c['resolved_rev0']} "
      f"(of which {c['resolved_pending_approval']} pending structural approval of proposed openings), unresolved "
      f"{c['unresolved_rev0']}")
    w(f"   Introduced by corrections in REV1..{R['final_revision']}: {c['new_findings']} findings (new crests needing vents, "
      f"relocated supports / valves clashing, ...) -> resolved {c['new_resolved']}, unresolved {c['new_unresolved']}")
    w(f"   Total: {c['findings_total']} findings -> resolved {c['resolved']}, unresolved {c['unresolved']} "
      f"(final revision {R['final_revision']}: {c['findings_final']} open findings)")
    w(f"   Final revision: connectivity {R['final_stats']['connectivity']}, flow balance {R['final_stats']['flow_balance']}, "
      f"equipment connections {R['final_stats']['equipment_connections']}")
    w("")
    w("8. UNRESOLVED ISSUES (documented, not filtered)")
    un = [i for i in R["issues"] if i["status"] == "UNRESOLVED"]
    if not un:
        w("   none")
    fd = {f["id"]: f for f in R["findings"]}
    for i in un:
        fs = [fd[x] for x in i["findings"] if fd[x]["status"] == "UNRESOLVED"]
        w(f"   {i['id']} {i['title']} (introduced {i['introduced']}): {len(fs)} of {len(i['findings'])} findings "
          f"remain")
        notes = sorted({f['note'] or '' for f in fs})
        for f in fs[:6]:
            w(f"      {f['id']} {f.get('element_final', f['element'])}: {R_MEAS(f)} {f['unit']} (limit {f['limit']}) at "
              f"{f.get('point_final') or f['point']}; detected {f['detected_in']} at {f['measured']} {f['unit']}")
        if len(fs) > 6:
            w(f"      ... {len(fs) - 6} more")
        for n in notes:
            w(f"      reason: {n}")
    w("   Proposed resolution for the support spans: add a beam-clamp hanger from the grid-line beam (or a hanger from the "
      "fan coil unit frame) at the marked corner - detail to be agreed with the structural engineer.")
    w("")
    w("9. PROPOSED STRUCTURAL MODIFICATIONS - REQUIRE STRUCTURAL ENGINEER APPROVAL")
    for b in R["bwo"]:
        w(f"   {b['id']} {b['object']}: {len(b['openings'])} opening(s) "
          + "; ".join(f"{o[3] - o[0]:.2f} x {o[4] - o[1]:.2f} x {o[5] - o[2]:.2f} m at ({(o[0] + o[3]) / 2:.2f}, "
                      f"{(o[1] + o[4]) / 2:.2f}, {(o[2] + o[5]) / 2:.2f})" for o in b["openings"]))
    w("   Implemented as reversible Boolean modifiers named HBC_S3_BWO_* (Stage 1 mesh data unchanged); cutters in "
      "HYD_93_BUILDERS_WORK_PROPOSED.")
    w("")
    w("10. MODEL INTEGRITY (previous stages)")
    I = R["integrity"]
    w(f"   intact: {I['intact']} | objects checked {I['objects_checked']} | modified {len(I['modified'])} | missing "
      f"{len(I['missing'])} | texts changed {len(I['texts_changed'])} | collections changed {len(I['collections_changed'])}")
    w(f"   Stage 1 objects with proposed-opening modifiers (mesh data unchanged): {len(I['bwo_hosts'])}")
    w("")
    w("11. QUANTITIES (final revision)")
    s = R["Q"]["summary"]
    for k, v in s.items():
        w(f"   {k}: {v}")
    w("   pipe length by system: " + ", ".join(f"{k} {v} m" for k, v in R["Q"]["pipe_length_m"]["by_system"].items()))
    w("")
    w("12. VIEWS AND PREVIEW RENDERS")
    for v in R["views"]:
        w(f"   {v['camera']:<30} view '{v['view']}' ({v['mode']}) -> {v['file']}")
    if R["renders"]:
        w(f"   {len(R['renders'])} renders written: " + ", ".join(R["renders"]))
    else:
        w("   No renders in this run (--no-render or interactive run). Cameras, materials and view presets are saved")
        w("   in the model; render them without rebuilding:")
        w("     blender -b HORIZON_BC_STAGE_03.blend -P horizon_bc_stage3_heating_cooling.py -- --render-only")
    w("   Visibility per view is set temporarily while rendering (single floor = L03 only, beams above hidden; "
      "superseded REV0 objects, REV0 open markers and builder's-work cutters never rendered).")
    w("")
    w("13. LIMITATIONS")
    for ln in LIMITATIONS:
        w("   - " + ln)
    w(bar)
    return "\n".join(L) + "\n"


LIMITATIONS = [
    "Demonstration model generated by an AI-assisted script: geometry is schematic at LOD 300-350 (no manufacturer "
    "families, no insulation joints, no pipe slopes, simplified valve bodies).",
    "Loads are steady-state preliminary peaks for perimeter zones per facade bay (no dynamic simulation, no "
    "hour-by-hour solar, simplified psychrometrics); internal gains are assigned to the Stage 2 air system.",
    "AHU coil duties assume no heat recovery (Stage 2 AHU model); heat recovery would reduce the heating coil "
    "duty substantially and is recommended (frost protection).",
    "Pressure losses use Darcy-Weisbach with a 1.35 fittings factor on the index run; component pressure drops "
    "are typical values, not selections. Pump duties are preliminary.",
    "Clash detection is mesh based (BVH) with 25 mm clearance on outer surfaces; flexible items (cables, sprinklers, "
    "ceilings) of future stages are represented only by reserved zones.",
    "Support spacing follows indicative tables; seismic restraint, anchors, guides and expansion compensation "
    "of the risers are not designed.",
    "Proposed openings are coordination proposals only; they are not structural checks.",
    "Plumbing, fire protection and electrical systems are NOT modelled (only reserved zones) - next stages.",
]


# =============================================================================
# 16. INTEGRITY, VIEWS, RENDERS, MAIN
# =============================================================================
def signature(ob):
    """Geometry fingerprint (vertices, topology, materials, placement; 0.1 mm) - Stage 2.1 method."""
    h = hashlib.sha1(ob.type.encode())
    if ob.type == "MESH":
        me = ob.data
        co = [0.0] * (3 * len(me.vertices))
        me.vertices.foreach_get("co", co)
        lv = [0] * len(me.loops)
        me.loops.foreach_get("vertex_index", lv)
        lt = [0] * len(me.polygons)
        me.polygons.foreach_get("loop_total", lt)
        mi = [0] * len(me.polygons)
        me.polygons.foreach_get("material_index", mi)
        h.update(repr([round(c, 4) for c in co]).encode())
        h.update(repr((lv, lt, mi)).encode())
        h.update(repr([m.name if m else "" for m in me.materials]).encode())
    h.update(repr([round(c, 4) for c in ob.location]).encode())
    return h.hexdigest()


def stage3_names():
    root = bpy.data.collections.get(ROOT)
    s = {ob.name for ob in bpy.data.objects if ob.get("HBC_Stage") == STAGE}
    if root:
        s |= {ob.name for ob in root.all_objects}
    return s


def snapshot():
    own = stage3_names()
    objs = {}
    for ob in bpy.data.objects:
        if ob.name in own:
            continue
        props = {k: str(ob[k]) for k in ob.keys() if not k.startswith("_")}
        objs[ob.name] = (signature(ob), json.dumps([m.name for m in ob.modifiers if not m.name.startswith(BWO_PREFIX)]),
                         hashlib.sha1(json.dumps(props, sort_keys=True).encode()).hexdigest(),
                         tuple(sorted(c.name for c in ob.users_collection)), ob.hide_render, ob.hide_viewport)
    texts = {t.name: hashlib.sha1(t.as_string().encode()).hexdigest() for t in bpy.data.texts if t.name not in TXT_ALL}
    hyd_colls = set()
    root = bpy.data.collections.get(ROOT)
    if root:
        hyd_colls = {c.name for c in root.children_recursive} | {ROOT}
    colls = {}
    for c in bpy.data.collections:
        if c.name in hyd_colls:
            continue
        lc = find_lc(bpy.context.view_layer.layer_collection, c.name)
        colls[c.name] = (len(c.objects), tuple(sorted(ch.name for ch in c.children)), lc.exclude if lc else None,
                         c.hide_render)
    sc = bpy.context.scene
    scene = {k: str(sc[k]) for k in sc.keys() if not k.startswith(("_", "HBC_Stage", "HBC_HYD_"))}
    return {"objects": objs, "texts": texts, "colls": colls, "scene": scene,
            "camera": sc.camera.name if sc.camera else None}


def compare(before, after):
    bo, ao = before["objects"], after["objects"]
    modified = sorted(k for k in bo if k in ao and bo[k] != ao[k])
    missing = sorted(k for k in bo if k not in ao)
    added = sorted(k for k in ao if k not in bo)
    texts = sorted(k for k in before["texts"] if before["texts"][k] != after["texts"].get(k))
    colls = sorted(k for k in before["colls"] if before["colls"][k] != after["colls"].get(k))
    scene = sorted(k for k in before["scene"] if before["scene"][k] != after["scene"].get(k))
    hosts = sorted({ob.name for ob in bpy.data.objects if any(m.name.startswith(BWO_PREFIX) for m in ob.modifiers)})
    return OrderedDict(intact=not (modified or missing or texts or colls or scene), objects_checked=len(bo),
                       modified=modified, missing=missing, added_non_stage3=added, texts_changed=texts,
                       collections_changed=colls, scene_props_changed=scene, bwo_hosts=hosts,
                       texts_checked=len(before["texts"]), collections_checked=len(before["colls"]),
                       method="sha1 of mesh data (vertices, topology, materials), placement, modifiers (except "
                              "HBC_S3_BWO_*), custom properties, collections and visibility of every pre-existing object; "
                              "sha1 of every pre-existing text block")


def add_camera(C, name, loc, target, lens=35.0, ortho=None):
    cam = bpy.data.cameras.new(name)
    cam.lens, cam.sensor_width, cam.clip_start, cam.clip_end = lens, 36.0, 0.05, 900.0
    if ortho:
        cam.type = "ORTHO"
        cam.ortho_scale = ortho
    ob = bpy.data.objects.new(name, cam)
    ob.location = Vector(loc)
    ob.rotation_euler = (Vector(target) - ob.location).to_track_quat("-Z", "Y").to_euler()
    ob["HBC_Stage"] = STAGE
    C["VIEW"].objects.link(ob)
    return ob


def setup_views(site, C):
    cams = _setup_views(site, C)
    modes = {ck: (fname, mode) for fname, ck, mode in RENDER_JOBS}
    for k, ob in cams.items():
        ob["HYD_view"] = k
        if k in modes:
            ob["HYD_render_file"] = f"HBC_S3_{modes[k][0]}.png"
            ob["HYD_view_mode"] = modes[k][1]
    return cams


def _setup_views(site, C):
    L3 = site.lv(2)
    cams = OrderedDict()
    cams["building"] = add_camera(C, "CAM_HYD_Building", (-36.0, -44.0, 46.0), (31.0, 30.0, 10.0), lens=30.0)
    cams["building_iso"] = add_camera(C, "CAM_HYD_Building_Networks", (-30.0, -38.0, 42.0), (29.4, 31.0, 11.0),
                                      lens=30.0)
    cams["roof_plant"] = add_camera(C, "CAM_HYD_RoofPlant_West", (16.0, 15.0, 33.5), (3.0, 33.0, 24.6), lens=30.0)
    cams["floor_L03"] = add_camera(C, "CAM_HYD_L03_Coordination", (-13.0, -17.0, L3["z"] + 30.0),
                                   (26.0, 30.0, L3["z"]), lens=32.0)
    cams["interior_L03"] = add_camera(C, "CAM_HYD_Interior_L03", (11.6, 15.0, L3["z"] + 1.75),
                                      (16.2, 5.0, L3["bs"] - 0.05), lens=20.0)
    cams["riser_L03"] = add_camera(C, "CAM_HYD_Riser_Exit_L03", (9.4, 5.6, L3["z"] + 1.70),
                                   (14.2, 0.6, L3["bs"] - 0.10), lens=20.0)
    cams["plan_L03"] = add_camera(C, "CAM_HYD_L03_Plan_SW", (14.6, 16.4, L3["z"] + 30.0), (14.6, 16.4, 0.0),
                                  ortho=64.0)
    return cams


def world_bbox(ob):
    bb = [ob.matrix_world @ Vector(c) for c in ob.bound_box]
    return (min(v.x for v in bb), min(v.y for v in bb), min(v.z for v in bb),
            max(v.x for v in bb), max(v.y for v in bb), max(v.z for v in bb))


class ViewState:
    """Temporarily changes object / collection visibility for a render and restores it."""

    def __init__(self):
        self.obj, self.lc = {}, {}

    def hide(self, ob, state=True):
        if ob.name not in self.obj:
            self.obj[ob.name] = ob.hide_render
        ob.hide_render = state

    def exclude(self, name, state):
        lc = find_lc(bpy.context.view_layer.layer_collection, name)
        if lc is None:
            return
        if name not in self.lc:
            self.lc[name] = lc.exclude
        lc.exclude = state

    def restore(self):
        for n, v in self.obj.items():
            ob = bpy.data.objects.get(n)
            if ob:
                ob.hide_render = v
        for n, v in self.lc.items():
            lc = find_lc(bpy.context.view_layer.layer_collection, n)
            if lc:
                lc.exclude = v
        self.obj, self.lc = {}, {}


def C_objects(name):
    c = bpy.data.collections.get(name)
    return list(c.objects) if c else []


RENDER_JOBS = [  # file name, camera, view mode
    ("01_Building_Overview", "building", "building"),
    ("02_Building_Hydronic_Networks", "building_iso", "isolated"),
    ("03_RoofPlant_West", "roof_plant", "roof"),
    ("04_L03_Single_Floor_Coordination", "floor_L03", "floor"),
    ("05_L03_Interior_Above_Ceiling", "interior_L03", "interior"),
    ("06_L03_Riser_Exit_Detail", "riser_L03", "interior"),
    ("07_L03_Plan_2D_SW_Quadrant", "plan_L03", "plan"),
]
HVAC_MARKERS = ("HVAC_92_",)          # Stage 2.1 resolved markers (hidden in the Stage 3 renders only)


def render_views(site, cams, out_dir, log=print, samples=None, res=None, only=None):
    """Preview renders of the RENDER_JOBS views (scene engine and settings; samples / resolution
    only when given). Visibility is changed only temporarily (ViewState) and restored."""
    sc = bpy.context.scene
    rs = sc.render
    saved = (sc.camera, rs.resolution_x, rs.resolution_y, rs.resolution_percentage, rs.filepath,
             rs.image_settings.file_format, sc.eevee.taa_render_samples)
    if res:
        rs.resolution_x, rs.resolution_y, rs.resolution_percentage = res[0], res[1], 100
    rs.image_settings.file_format = "PNG"
    if samples:
        sc.eevee.taa_render_samples = samples
    os.makedirs(out_dir, exist_ok=True)
    s1 = [ob for ob in bpy.data.collections[STAGE1_ROOT].all_objects if ob.type == "MESH"]
    keep_iso = set()
    for cn in ("00_SITE_GRIDS_LEVELS",):
        c = bpy.data.collections.get(cn)
        if c:
            keep_iso |= {ob.name for ob in c.all_objects}
    hvac_root = bpy.data.collections.get(HVAC_ROOT)
    hvac_colls = [c.name for c in hvac_root.children] if hvac_root else []
    hvac_markers = [c.name for c in (hvac_root.children_recursive if hvac_root else []) if c.name.startswith(HVAC_MARKERS)]
    L3 = site.lv(2)
    files = []
    vs = ViewState()
    for fname, ck, mode in RENDER_JOBS:
        if only and ck not in only and fname not in only:
            continue
        if ck not in cams:
            log(f"[HYD] view {ck} has no camera - skipped")
            continue
        for c in EXCLUDED_COLLS:
            vs.exclude(COLL[c], True)
        for c in hvac_markers:
            vs.exclude(c, True)
        vs.exclude(COLL["RESERVE"], mode not in ("floor", "plan"))
        vs.exclude(COLL["RESOLVED"], mode != "floor")
        if mode == "isolated":
            for ob in s1:
                if ob.name not in keep_iso:
                    vs.hide(ob)
            for c in hvac_colls:
                vs.exclude(c, True)
        if mode in ("floor", "interior", "plan"):
            top = L3["zn"] + 0.05 if mode == "interior" else L3["bs"] - 0.05   # interior keeps beams and slab overhead
            for ob in s1:
                bb = world_bbox(ob)
                if bb[2] > top or bb[5] < L3["z"] - 0.05:
                    vs.hide(ob)
            for i in site.occ:
                code = site.code(i)
                vs.exclude(f"HYD_{code}", code != L3["code"])
                vs.exclude(f"HVAC_{code}", code != L3["code"])
            for c in ("PLANT", "ROOF", "ROOF_SUP"):
                vs.exclude(COLL[c], True)
            vs.exclude("HVAC_00_ROOF_PLANT", True)
            if mode != "interior":
                for c in ("RISER", "RISER_SUP"):
                    vs.exclude(COLL[c], True)
                vs.exclude("HVAC_01_RISERS", True)
            for c in ("RESOLVED", "UNRESOLVED"):
                for ob in C_objects(COLL[c]):
                    if ob.get("HYD_level") != L3["code"]:
                        vs.hide(ob)
        sc.camera = cams[ck]
        path = os.path.join(out_dir, f"HBC_S3_{fname}.png")
        rs.filepath = path
        t0 = time.time()
        bpy.ops.render.render(write_still=True)
        files.append(path)
        log(f"[HYD] render {fname} ({time.time() - t0:.1f} s)")
        vs.restore()
    (sc.camera, rs.resolution_x, rs.resolution_y, rs.resolution_percentage, rs.filepath,
     rs.image_settings.file_format, sc.eevee.taa_render_samples) = saved
    return files


def parse_args(argv):
    a = {"in": None, "out": None, "reports": None, "render": True, "samples": None, "res": None,
         "render_only": False, "views": None}
    if argv is None:
        argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    i = 0
    while i < len(argv):
        k = argv[i]
        if k in ("--in", "--out", "--reports", "--samples", "--res", "--views") and i + 1 < len(argv):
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
        if k == "--no-render":
            a["render"] = False
        elif k == "--render-only":
            a["render_only"] = True
        i += 1
    return a


def render_only(a, log=print):
    """Render the saved Stage 3 views without rebuilding the model (local GPU workstation).
    The .blend file is not modified or saved."""
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    vc = bpy.data.collections.get(COLL["VIEW"])
    if vc is None:
        raise RuntimeError("no Stage 3 views found - open HORIZON_BC_STAGE_03.blend or pass --in")
    cams = {ob["HYD_view"]: ob for ob in vc.objects if ob.type == "CAMERA" and "HYD_view" in ob}
    site = Site()
    base = os.path.dirname(bpy.data.filepath) or os.getcwd()
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base, REPORT_DIR)
    files = render_views(site, cams, os.path.join(rep_dir, "renders"), log, samples=a["samples"], res=a["res"],
                         only=a["views"])
    log(f"[HYD] {len(files)} renders written to {os.path.join(rep_dir, 'renders')}")
    return files


def rev0_info_of(order0):
    info, bbs = {}, {}
    for n, sp in enumerate(order0):
        geo = Geo()
        sp.build(geo)
        if not geo.f:
            continue
        info[sp.key] = {"hash": geo_hash(geo), "order": n + 1}
        bbs[sp.key] = bbox_of(geo.v)
    return info, bbs


def rev0_records(g0, order0, ids, info0, bbs0, final_change, final_obj, sup_map):
    recs = []
    total = len(order0)
    for n, sp in enumerate(order0):
        if sp.key not in info0:
            continue
        ch = final_change.get(sp.key)
        change = "unchanged" if ch == "unchanged" else ("superseded" if ch == "modified" else "removed")
        obname = final_obj.get(sp.key) if change == "unchanged" else sup_map.get(sp.key)
        rec = element_record(g0, sp, ids[sp.key], ids, n + 1, total, "REV0", change, n + 1, obname, bbs0[sp.key])
        recs.append(rec)
    return recs


def counter_timeline(recs, step=500):
    """Cumulative statistics along the presentation draw order (dynamic counters)."""
    out = []
    c = {"pipe_length_m": 0.0, "heating_pipe_m": 0.0, "chilled_pipe_m": 0.0, "pipes": 0, "fittings": 0,
         "valves_accessories": 0, "fan_coil_units": 0, "equipment": 0, "supports": 0}
    n = len(recs)
    for j, r in enumerate(recs):
        cls = r["class"]
        if cls == "Pipe":
            c["pipes"] += 1
            c["pipe_length_m"] += r["length_m"] or 0.0
            if is_heating(r["system"]):
                c["heating_pipe_m"] += r["length_m"] or 0.0
            else:
                c["chilled_pipe_m"] += r["length_m"] or 0.0
        elif cls == "Pipe Fitting":
            c["fittings"] += 1
        elif cls == "Pipe Accessory":
            c["valves_accessories"] += 1
        elif cls == "Pipe Support":
            c["supports"] += 1
        elif r["type"].startswith("Fan Coil"):
            c["fan_coil_units"] += 1
        elif cls == "Mechanical Equipment":
            c["equipment"] += 1
        end_phase = j == n - 1 or recs[j + 1]["phase"] != r["phase"]
        if end_phase or (j + 1) % step == 0:
            out.append(OrderedDict([("draw_order", r["draw_order"]), ("draw_t", r["draw_t"]), ("phase", r["phase"]),
                                    ("phase_end", end_phase)] + [(k, r2(v) if isinstance(v, float) else v)
                                                                 for k, v in c.items()]))
    return out


def bwo_list(design):
    out = []
    for n, (obj, boxes) in enumerate(sorted(design.bwo.items()), 1):
        out.append(OrderedDict(id=f"S3-BWO-{n:02d}", object=obj, modifier=f"{BWO_PREFIX}_{n:02d}",
                               cutter_object=f"HYD_BWO_Cutter_{n:02d}", openings=boxes,
                               status="PROPOSED - requires structural approval",
                               method="Boolean DIFFERENCE modifier (Exact, self intersection) with a hidden cutter in "
                                      "HYD_93_BUILDERS_WORK_PROPOSED; Stage 1 mesh data untouched; delete the modifier "
                                      "to restore the Stage 2.1 geometry"))
    return out


def corrections_json(R, hist, ids, ident_fids, recs, recs0, sup_map, Q0, Qf, cams, files):
    findings, issues = R["findings"], R["issues"]
    rounds = rounds_table(hist)
    for r, h in zip(rounds, hist):
        r["connectivity"] = h["v"].stats.get("connectivity")
        r["flow_balance"] = h["v"].stats.get("flow_balance")
        r["equipment_connections"] = h["v"].stats.get("equipment_connections")
        r["support_runs_checked"] = h["v"].stats.get("support_runs_checked")
        r["reserve_zones"] = h["v"].stats.get("reserve_zones")
    actions = all_actions(hist, ids, ident_fids)
    bwo = R["bwo"]
    for b in bwo:
        acts = [a for a in actions if a["kind"] == "bwo" and a["parameters"].get("object") == b["object"]]
        b["actions"] = [a["id"] for a in acts]
        fs = sorted({x for a in acts for x in a["findings"] if x.startswith("S3-F-")})
        b["findings"] = fs
        fd = {f["id"]: f for f in findings}
        b["issues"] = sorted({fd[x]["issue"] for x in fs if x in fd})
    fcount = defaultdict(int)
    for f in findings:
        fcount[f["status"]] += 1
    resolve_steps = []
    for h in hist[1:]:
        fs = [f["id"] for f in findings if f["resolved_in"] == h["revision"]]
        resolve_steps.append({"revision": h["revision"], "round": h["round"], "resolved_findings": fs,
                              "actions_applied": [a["id"] for a in actions if a["applied_in"] == h["revision"]],
                              "open_findings_after": h["v"].stats["by_rule"]})
    changes = defaultdict(list)
    for r in recs:
        changes[r["change"]].append(r["id"])
    removed = [r["id"] for r in recs0 if r["change"] == "removed"]
    qchg = OrderedDict()
    for k in Qf["summary"]:
        a, b = Q0["summary"].get(k), Qf["summary"][k]
        qchg[k] = {"REV0": a, hist[-1]["revision"]: b,
                   "delta": r2(b - a) if isinstance(a, (int, float)) and isinstance(b, (int, float)) else None}
    J = OrderedDict()
    J["project"] = "HORIZON BUSINESS CENTER"
    J["stage"] = 3
    J["title"] = "Heating and cooling (hydronic) design validation and corrections"
    J["units"] = "m, m/s, L/s, kW, Pa/m"
    J["disclaimer"] = DISCLAIMER
    J["run"] = R["run"]
    J["revisions"] = [{"rev": h["round"] - 1, "label": h["revision"], "elements": len(h["g"].specs),
                       "source": "first-pass layout" if h["round"] == 1 else f"corrections of round {h['round'] - 1}",
                       "elements_text": (TXT["elements_rev0"] if h["round"] == 1 else
                                         TXT["elements"] if h is hist[-1] else None),
                       "quantities_text": (TXT["quantities_rev0"] if h["round"] == 1 else
                                           TXT["quantities"] if h is hist[-1] else None)} for h in hist]
    J["rules"] = RULES
    J["validation_rounds"] = rounds
    J["counters"] = R["counters"]
    J["issues"] = issues
    J["findings"] = findings
    J["actions"] = actions
    J["builders_work_revisions"] = bwo
    J["element_changes"] = OrderedDict(
        counts={"unchanged": len(changes["unchanged"]), "modified": len(changes["modified"]),
                "added": len(changes["added"]), "removed": len(removed),
                "superseded_objects": len(set(sup_map.values()))},
        modified=changes["modified"], added=changes["added"], removed=removed,
        superseded_objects=sorted(set(sup_map.values())),
        id_policy="IDs follow the REV0 presentation order ({SYSTEM}-{WING}-{LEVEL}-{seq:05d}); modified elements keep "
                  "their ID, elements added by corrections continue the sequence, removed IDs are never reused; "
                  "REV0 geometry of modified / removed elements is kept hidden in HYD_80_SUPERSEDED_REV0")
    J["quantity_changes"] = {"summary": qchg}
    J["integrity"] = R["integrity"]
    marker = OrderedDict(open_rev0=COLL["OPEN"], resolved=COLL["RESOLVED"], unresolved=COLL["UNRESOLVED"])
    J["animation_data"] = OrderedDict(
        note="presentation stage: draw REV0 in draw_order (CAD plan_path first, then 3D), detect REV0 findings in "
             "detect_order (red markers), then per resolve step hide the superseded REV0 objects, show the corrected "
             "elements and switch the markers to green; unresolved findings stay red. Colours: heating orange, "
             "chilled water purple, ventilation blue (Stage 2), fire protection red (reserved)",
        draw_rev0={"text": TXT["elements_rev0"], "order_key": "draw_order"},
        draw_final={"text": TXT["elements"], "order_key": "draw_order", "revision": hist[-1]["revision"]},
        phases=R["phases"],
        detect_order=[f["id"] for f in sorted(findings, key=lambda x: x["detect_order"]) if f["detected_in"] == "REV0"],
        detect_order_by_revision={h["revision"]: [f["id"] for f in findings if f["detected_in"] == h["revision"]]
                                  for h in hist},
        resolve_steps=resolve_steps,
        marker_collections=marker, superseded_collection=COLL["REV0"], builders_work_collection=COLL["BWO"],
        status_counts=dict(sorted(fcount.items())),
        counter_timeline_final=counter_timeline(recs),
        counter_timeline_rev0=counter_timeline(recs0),
        findings_timeline=[{"round": r["round"], "revision": r["revision"], "findings": r["findings_total"],
                            "by_rule": r["findings_by_rule"]} for r in rounds],
        cameras={k: v.name for k, v in cams.items()},
        renders=[os.path.basename(f) for f in files],
        circle_note="circle_rev0 / circle_final = 2D marker circle in plan (centre, radius, level) for the CAD view; "
                    "bbox = 3D marker box")
    return J


def main(argv=None):
    t_start = time.time()
    a = parse_args(argv)
    log = print
    if a["render_only"]:
        return render_only(a, log)
    if a["in"]:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a["in"]))
    sc = bpy.context.scene
    if "HBC_DesignData.json" not in bpy.data.texts or HVAC_ROOT not in bpy.data.collections:
        raise RuntimeError("Stage 2.1 model not found: open HORIZON_BC_STAGE_02_1.blend (or a Stage 3 file) or pass --in")
    rolled = rollback()
    prev_stage = sc.get("HBC_Stage")
    if not (isinstance(prev_stage, (int, float)) and abs(float(prev_stage) - 2.1) < 1e-3):
        log(f"[HYD] warning: scene HBC_Stage = {prev_stage} (expected 2.1)")
    prev_cam = sc.camera.name if sc.camera else ""
    log(f"[HYD] Stage 3 start ({'previous Stage 3 run rolled back' if rolled else 'fresh'}); Blender "
        f"{bpy.app.version_string}")
    before = snapshot()
    baseline_digest = hashlib.sha1(json.dumps(before, sort_keys=True, default=str).encode()).hexdigest()
    site = Site()
    loads = compute_loads(site)
    root, C = build_collections(site)
    M = build_materials()
    obs = Obstacles()
    n1, nh = obs.build()
    log(f"[HYD] obstacles: {n1} Stage 1 objects, {nh} active HVAC objects (superseded REV0 / markers excluded)")
    hist = revision_loop(site, obs, loads, C, M, log)
    h0, hf = hist[0], hist[-1]
    g0, gf = h0["g"], hf["g"]
    # --- IDs and presentation order
    order0, orderf = ordered(g0), ordered(gf)
    ids = {}
    for n, sp in enumerate(order0, 1):
        ids[sp.key] = make_id(sp, n)
    nxt = len(order0)
    for sp in orderf:
        if sp.key not in ids:
            nxt += 1
            ids[sp.key] = make_id(sp, nxt)
    for h in hist[1:-1]:                    # elements that existed only in an intermediate revision
        for sp in ordered(h["g"]):
            if sp.key not in ids:
                nxt += 1
                ids[sp.key] = make_id(sp, nxt)
    # --- Blender objects
    info0, bbs0 = rev0_info_of(order0)
    recs, objs = materialize(gf, C, M, ids, orderf, info0, hf["revision"])
    final_change = {r["key"]: r["change"] for r in recs}
    final_obj = {r["key"]: r["object"] for r in recs}
    sup_keys = {k for k in info0 if final_change.get(k) != "unchanged"}
    sup_map = build_superseded(g0, sup_keys, M, C, ids)
    for r in recs:
        if r["key"] in sup_map:
            r["supersedes"] = sup_map[r["key"]]
            objs[r["key"]]["HYD_supersedes"] = sup_map[r["key"]]
    recs0 = rev0_records(g0, order0, ids, info0, bbs0, final_change, final_obj, sup_map)
    log(f"[HYD] objects: {len(recs)} elements ({sum(1 for r in recs if r['change'] == 'modified')} modified, "
        f"{sum(1 for r in recs if r['change'] == 'added')} added), {len(set(sup_map.values()))} superseded REV0 objects")
    # --- findings, issues, markers
    findings, issues, ident_fids = process_findings(hist, ids, M, C)
    by_id = {r["id"]: r for r in recs}
    by_id0 = {r["id"]: r for r in recs0}
    for f in findings:
        for eid in (f["element"], f["other"]):
            for tab in (by_id, by_id0):
                r = tab.get(eid)
                if r is not None and f["issue"] not in r["issues"]:
                    r["issues"].append(f["issue"])
    for r in recs:
        if r["issues"]:
            objs[r["key"]]["HYD_issues"] = ",".join(r["issues"])
    # --- quantities
    Q0 = compute_quantities(g0, loads, ids, "REV0")
    Qf = compute_quantities(gf, loads, ids, hf["revision"])
    # --- view state, scene properties, cameras
    for k in EXCLUDED_COLLS:
        set_exclude(COLL[k], True)
    sc["HBC_Stage3_prev_stage"] = prev_stage if prev_stage is not None else 2.1
    sc["HBC_Stage3_prev_camera"] = prev_cam
    cams = setup_views(site, C)
    # --- output locations
    out = a["out"]
    if out is None and bpy.app.background:
        base = os.path.dirname(bpy.data.filepath) if bpy.data.filepath else os.getcwd()
        out = os.path.join(base, DEFAULT_OUT)
    base_dir = os.path.dirname(os.path.abspath(out)) if out else (os.path.dirname(bpy.data.filepath) or os.getcwd())
    rep_dir = os.path.abspath(a["reports"]) if a["reports"] else os.path.join(base_dir, REPORT_DIR)
    files = []
    if a["render"] and bpy.app.background:
        files = render_views(site, cams, os.path.join(rep_dir, "renders"), log, samples=a["samples"], res=a["res"],
                             only=a["views"])
    sc.camera = cams["building"]
    # --- integrity of the previous stages
    after = snapshot()
    integ = compare(before, after)
    integ["baseline_digest"] = baseline_digest
    integ["stage1_objects"] = len(bpy.data.collections[STAGE1_ROOT].all_objects)
    integ["stage2_objects"] = sum(1 for ob in bpy.data.objects if ob.get("HBC_Stage") == 2)
    integ["hvac_objects_in_clash_set"] = nh
    log(f"[HYD] integrity: intact={integ['intact']} ({integ['objects_checked']} objects, {len(integ['bwo_hosts'])} "
        f"objects carry proposed-opening modifiers)")
    # --- counters, reports
    fst = defaultdict(int)
    for f in findings:
        fst[f["status"]] += 1
    rev0f = [f for f in findings if f["detected_in"] == "REV0"]
    counters = OrderedDict(
        validation_rounds=len(hist), final_revision=hf["revision"],
        findings_rev0=len(rev0f), findings_by_rule_rev0=h0["v"].stats["by_rule"],
        issues_rev0=len({f["issue"] for f in rev0f}), issues_total=len(issues),
        resolved_rev0=sum(1 for f in rev0f if f["status"].startswith("RESOLVED")),
        unresolved_rev0=sum(1 for f in rev0f if f["status"] == "UNRESOLVED"),
        new_findings=len(findings) - len(rev0f),
        new_resolved=sum(1 for f in findings if f["detected_in"] != "REV0" and f["status"].startswith("RESOLVED")),
        new_unresolved=sum(1 for f in findings if f["detected_in"] != "REV0" and f["status"] == "UNRESOLVED"),
        findings_total=len(findings),
        resolved=fst["RESOLVED"] + fst["RESOLVED_PENDING_STRUCTURAL_APPROVAL"],
        resolved_pending_approval=fst["RESOLVED_PENDING_STRUCTURAL_APPROVAL"],
        unresolved=fst["UNRESOLVED"],
        findings_final=len(hf["F"]), findings_by_rule_final=hf["v"].stats["by_rule"],
        corrections_applied=sum(len(h["actions"]) for h in hist),
        proposed_openings=sum(len(v) for v in hf["design"].bwo.values()),
        elements=len(recs), elements_rev0=len(recs0),
        pipe_length_m=Qf["summary"]["pipe_length_m"], heating_pipe_length_m=Qf["summary"]["heating_pipe_length_m"],
        chilled_water_pipe_length_m=Qf["summary"]["chilled_water_pipe_length_m"],
        fittings=Qf["summary"]["fittings"], valves_and_accessories=Qf["summary"]["valves_and_accessories"],
        fan_coil_units=Qf["summary"]["fan_coil_units"], plant_equipment=Qf["summary"]["plant_equipment"],
        supports=Qf["summary"]["supports"],
        cooling_design_kW=r2(sum(p["design_cooling_kW"] for p in loads["plant"].values())),
        heating_design_kW=r2(sum(p["design_heating_kW"] for p in loads["plant"].values())))
    meta = elements_meta(recs, gf, hf["revision"])
    meta0 = elements_meta(recs0, g0, "REV0")
    R = OrderedDict(script=os.path.basename(__file__) if "__file__" in globals() else "horizon_bc_stage3_heating_cooling.py",
                    blender=bpy.app.version_string, run_seconds=None, final_revision=hf["revision"], Q=Qf,
                    rounds=rounds_table(hist), counters=counters, findings=findings, issues=issues,
                    bwo=bwo_list(hf["design"]), integrity=integ, phases=meta["phases"],
                    final_stats={k: hf["v"].stats.get(k) for k in ("connectivity", "flow_balance", "equipment_connections")},
                    views=[{"camera": ob.name, "view": k, "mode": ob.get("HYD_view_mode", "-"),
                            "file": ob.get("HYD_render_file", "-")} for k, ob in cams.items()],
                    renders=[os.path.basename(f) for f in files])
    R["run_seconds"] = round(time.time() - t_start, 1)
    R["run"] = OrderedDict(date=time.strftime("%Y-%m-%d %H:%M"), script=R["script"], blender=R["blender"],
                           input=bpy.data.filepath, rolled_back_previous_stage3=rolled, seconds=R["run_seconds"],
                           max_rounds=MAX_ROUNDS)
    J = corrections_json(R, hist, ids, ident_fids, recs, recs0, sup_map, Q0, Qf, cams, files)
    texts = OrderedDict()
    texts[TXT["elements"]] = elements_json(meta)
    texts[TXT["elements_rev0"]] = elements_json(meta0)
    texts[TXT["quantities"]] = json.dumps(Qf, indent=1) + "\n"
    texts[TXT["quantities_rev0"]] = json.dumps(Q0, indent=1) + "\n"
    texts[TXT["corrections"]] = json.dumps(J, indent=1) + "\n"
    texts[TXT["report"]] = report_text(R)
    for name, body in texts.items():
        write_text(name, body)
    sc["HBC_Stage"] = 3.0
    sc["HBC_HYD_Elements"] = len(recs)
    sc["HBC_HYD_Revision"] = len(hist) - 1
    sc["HBC_HYD_Findings_REV0"] = len(rev0f)
    sc["HBC_HYD_Unresolved"] = fst["UNRESOLVED"]
    if out:
        os.makedirs(rep_dir, exist_ok=True)
        for name, body in texts.items():
            d = base_dir if name in (TXT["elements"], TXT["quantities"], TXT["corrections"], TXT["report"]) else rep_dir
            with open(os.path.join(d, name), "w", encoding="utf-8") as fh:
                fh.write(body)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(out))
        log(f"[HYD] saved {out}")
    log(f"[HYD] done in {time.time() - t_start:.1f} s: {len(recs)} elements, REV0 findings {len(rev0f)}, resolved "
        f"{counters['resolved']} ({counters['resolved_pending_approval']} pending structural approval), unresolved "
        f"{counters['unresolved']}, new {counters['new_findings']}")
    return R


if __name__ == "__main__":
    main()
