#!/usr/bin/env python3
"""Generates verification models and analytical references.

Expected values are computed here from closed-form beam theory and statics,
independently of the Rust engine. Never paste engine output into a case.

Run from the repository root:  python3 tools/gen_cases.py
Re-running rewrites model.json and case.json and refreshes model_sha256; do
that only when a case is intentionally changed, and review the diff.
"""
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "verification" / "cases"
TOL_FILE = "../../tolerances.json"
ORACLE_PENDING = {"sap2000": "oracle_pending", "independent": "analytical"}

E, NU = 200e9, 0.3


def model(title, joints, frames, sections, patterns, joint_loads=(), frame_loads=(), cases=None,
          combos=(), units=None, materials=None, schema=1, constraints=(), imposed=(),
          area_sections=(), areas=(), area_loads=(), spectra=(), mass_source=None,
          links=(), cables=(), tendons=(), time_functions=()):
    # Cases created before schema v2 stay at v1 on purpose: they exercise the
    # v1 -> v2 migration end to end (decision 0007).
    extra = {"constraints": list(constraints)} if constraints else {}
    if imposed:
        extra["joint_displacements"] = list(imposed)
    if links:
        extra["links"] = list(links)
    if cables:
        extra["cables"] = list(cables)
    if tendons:
        extra["tendons"] = list(tendons)
    if time_functions:
        extra["time_functions"] = list(time_functions)
    if areas:
        extra.update(area_sections=list(area_sections), areas=list(areas), area_loads=list(area_loads))
    if spectra:
        extra["response_spectra"] = list(spectra)
    if mass_source:
        extra["mass_source"] = mass_source
    return {
        **extra,
        "schema_version": schema,
        "title": title,
        "units": units or {"force": "N", "length": "m"},
        "materials": materials or [{"name": "STEEL", "e": E, "nu": NU, "unit_weight": 0.0}],
        "sections": sections,
        "joints": joints,
        "frames": frames,
        "load_patterns": patterns,
        "joint_loads": list(joint_loads),
        "frame_loads": list(frame_loads),
        "load_cases": cases or [{"type": "LinearStatic", "name": "LC1", "loads": [{"pattern": patterns[0]["name"], "scale": 1.0}]}],
        "combinations": list(combos),
    }


def J(name, x, y, z, r=None):
    return {"name": name, "x": x, "y": y, "z": z, "restraint": r or [False] * 6}


FIX = [True] * 6
SEC = {"name": "B", "material": "STEEL", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}


def exp(result, case, entity, component, value, unit, rel=None, step=None):
    d = {"result": result, "case": case, "entity": entity, "component": component, "value": value, "unit": unit}
    if rel is not None:
        d["rel"] = rel
    if step is not None:
        d["step"] = step
    return d


def write(case_id, title, features, mdl, reference, expected=(), expected_status=(), tol="linear-closed-form-v1",
          oracle=ORACLE_PENDING):
    d = ROOT / case_id
    d.mkdir(parents=True, exist_ok=True)
    text = json.dumps(mdl, indent=2) + "\n"
    (d / "model.json").write_text(text, encoding="utf-8", newline="\n")
    case = {
        "case_id": case_id,
        "title": title,
        "feature_ids": features,
        "model": "model.json",
        "model_sha256": hashlib.sha256(text.encode("utf-8")).hexdigest(),
        "tolerances_file": TOL_FILE,
        "tolerances_id": tol,
        "reference": reference,
        "expected_status": list(expected_status),
        "expected": list(expected),
        "oracle": oracle,
    }
    (d / "case.json").write_text(json.dumps(case, indent=2) + "\n", encoding="utf-8", newline="\n")


# ---------------------------------------------------------------- V-LIN-001
L, P, I = 3.0, 10_000.0, 1e-4
uz = -P * L**3 / (3 * E * I)          # -0.0045
ry = P * L**2 / (2 * E * I)           # 0.00225
work = P * abs(uz) / 2                 # 22.5
ref_cant = {
    "kind": "analytical",
    "source": "Euler-Bernoulli cantilever with tip load (guide §21.1)",
    "derivation": ["Uz = -P L^3/(3 E I)", "Ry = P L^2/(2 E I)", "Rz = P, My = -P L", "W = P |Uz| / 2"],
}
zero_disp = [exp("joint_displacement", "LC1", "2", c, 0.0, u) for c, u in
             [("UX", "m"), ("UY", "m"), ("RX", "rad"), ("RZ", "rad")]]
base = model(
    "V-LIN-001 cantilever, tip load",
    [J("1", 0, 0, 0, FIX), J("2", 3, 0, 0)],
    [{"name": "F1", "i": "1", "j": "2", "section": "B"}],
    [SEC], [{"name": "TIP"}],
    joint_loads=[{"pattern": "TIP", "joint": "2", "values": [0, 0, -P, 0, 0, 0]}],
)
# Station actions in the struktal convention (decision 0003): for this member
# local 1 = +X, 2 = +Z, 3 = -Y. Free body [x, L]: M3(x) = -P (L - x).
write("V-LIN-001", "Cantilever along X, tip load -Z", ["F01", "F02", "F06", "F08", "F18"], base, ref_cant, [
    exp("joint_displacement", "LC1", "2", "UZ", uz, "m"),
    exp("joint_displacement", "LC1", "2", "RY", ry, "rad"),
    *zero_disp,
    exp("joint_reaction", "LC1", "1", "FZ", P, "N"),
    exp("joint_reaction", "LC1", "1", "MY", -P * L, "N*m"),
    exp("joint_reaction", "LC1", "1", "FX", 0.0, "N"),
    exp("joint_reaction", "LC1", "1", "MX", 0.0, "N*m"),
    exp("external_work", "LC1", "", "", work, "J"),
    exp("frame_station", "LC1", "F1", "M3", -P * L, "N*m", 0.0),
    exp("frame_station", "LC1", "F1", "M3", -P * L / 2, "N*m", 0.5),
    exp("frame_station", "LC1", "F1", "M3", 0.0, "N*m", 1.0),
    exp("frame_station", "LC1", "F1", "V2", -P, "N", 0.5),
    exp("frame_station", "LC1", "F1", "M2", 0.0, "N*m", 0.5),
    exp("frame_station", "LC1", "F1", "P", 0.0, "N", 0.5),
])

# Rotated 45° about Z: same physics, global components rotate.
c = L / math.sqrt(2)
rot = json.loads(json.dumps(base))
rot["title"] = "V-LIN-001-ROT cantilever rotated 45 deg about Z"
rot["joints"][1].update({"x": c, "y": c})
write("V-LIN-001-ROT", "Cantilever rotated 45 deg in plan", ["F01", "F02", "F08"], rot, ref_cant, [
    exp("joint_displacement", "LC1", "2", "UZ", uz, "m"),
    exp("joint_displacement", "LC1", "2", "RX", -ry / math.sqrt(2), "rad"),
    exp("joint_displacement", "LC1", "2", "RY", ry / math.sqrt(2), "rad"),
    exp("joint_displacement", "LC1", "2", "UX", 0.0, "m"),
    exp("joint_reaction", "LC1", "1", "FZ", P, "N"),
    exp("joint_reaction", "LC1", "1", "MX", P * c, "N*m"),
    exp("joint_reaction", "LC1", "1", "MY", -P * c, "N*m"),
    exp("external_work", "LC1", "", "", work, "J"),
])

# Reversed connectivity: member from free end to support.
rev = json.loads(json.dumps(base))
rev["title"] = "V-LIN-001-REV cantilever with reversed connectivity"
rev["frames"][0].update({"i": "2", "j": "1"})
write("V-LIN-001-REV", "Cantilever with I/J reversed, same supports", ["F01", "F08"], rev, ref_cant, [
    exp("joint_displacement", "LC1", "2", "UZ", uz, "m"),
    exp("joint_displacement", "LC1", "2", "RY", ry, "rad"),
    exp("joint_reaction", "LC1", "1", "FZ", P, "N"),
    exp("joint_reaction", "LC1", "1", "MY", -P * L, "N*m"),
    exp("external_work", "LC1", "", "", work, "J"),
])

# Same structure in kN and mm; results are reported in SI and must match.
knmm = json.loads(json.dumps(base))
knmm["title"] = "V-LIN-001-KNMM cantilever in kN, mm"
knmm["units"] = {"force": "kN", "length": "mm"}
knmm["materials"][0]["e"] = 200.0                     # kN/mm²
knmm["sections"][0].update({"area": 1e4, "i33": 1e8, "i22": 1e8, "j": 2e8})
knmm["joints"][1]["x"] = 3000.0
knmm["joint_loads"][0]["values"] = [0, 0, -10.0, 0, 0, 0]
write("V-LIN-001-KNMM", "Cantilever with kN/mm input units", ["F01", "F08", "units"], knmm, ref_cant, [
    exp("joint_displacement", "LC1", "2", "UZ", uz, "m"),
    exp("joint_displacement", "LC1", "2", "RY", ry, "rad"),
    exp("joint_reaction", "LC1", "1", "FZ", P, "N"),
    exp("joint_reaction", "LC1", "1", "MY", -P * L, "N*m"),
    exp("external_work", "LC1", "", "", work, "J"),
])

# ---------------------------------------------------------------- V-LIN-002
La, Pa, A = 2.0, 100_000.0, 0.01
ux = Pa * La / (E * A)
write("V-LIN-002", "Axial bar, tension", ["F02", "F08"], model(
    "V-LIN-002 axial bar",
    [J("1", 0, 0, 0, FIX), J("2", La, 0, 0)],
    [{"name": "F1", "i": "1", "j": "2", "section": "B"}],
    [SEC], [{"name": "AX"}],
    joint_loads=[{"pattern": "AX", "joint": "2", "values": [Pa, 0, 0, 0, 0, 0]}],
), {"kind": "analytical", "source": "Hooke's law for a prismatic bar", "derivation": ["u = P L/(E A)", "N = P (tension)"]}, [
    exp("joint_displacement", "LC1", "2", "UX", ux, "m"),
    exp("joint_displacement", "LC1", "2", "UZ", 0.0, "m"),
    exp("joint_reaction", "LC1", "1", "FX", -Pa, "N"),
    exp("frame_station", "LC1", "F1", "P", Pa, "N", 0.5),
    exp("external_work", "LC1", "", "", Pa * ux / 2, "J"),
])

# ---------------------------------------------------------------- V-LIN-003
# Simply supported, two elements, live UDL + self-weight + linear combination.
Ls, w = 6.0, 5000.0
gamma = 78_500.0
wd = gamma * A
PIN = [True, True, True, True, False, False]
ROL = [False, True, True, False, False, False]


def ss_mid_defl(q):
    return -5 * q * Ls**4 / (384 * E * I)


def ss_end_rot(q):
    return q * Ls**3 / (24 * E * I)


mats = [{"name": "STEEL", "e": E, "nu": NU, "unit_weight": gamma}]
write("V-LIN-003", "Simply supported beam: UDL, self-weight, 1.2D+1.6L", ["F02", "F06", "F07", "F08", "F16", "F18"], model(
    "V-LIN-003 simply supported beam",
    [J("A", 0, 0, 0, PIN), J("M", Ls / 2, 0, 0), J("B", Ls, 0, 0, ROL)],
    [{"name": "F1", "i": "A", "j": "M", "section": "B"}, {"name": "F2", "i": "M", "j": "B", "section": "B"}],
    [SEC], [{"name": "DEAD", "self_weight_multiplier": 1.0}, {"name": "LIVE"}],
    frame_loads=[
        {"pattern": "LIVE", "frame": "F1", "load": {"kind": "Uniform", "direction": "Gravity", "value": w}},
        {"pattern": "LIVE", "frame": "F2", "load": {"kind": "Uniform", "direction": "Gravity", "value": w}},
    ],
    cases=[
        {"type": "LinearStatic", "name": "DEAD", "loads": [{"pattern": "DEAD", "scale": 1.0}]},
        {"type": "LinearStatic", "name": "LIVE", "loads": [{"pattern": "LIVE", "scale": 1.0}]},
    ],
    combos=[{"type": "LinearAdd", "name": "ULS", "cases": [{"case": "DEAD", "scale": 1.2}, {"case": "LIVE", "scale": 1.6}]}],
    materials=mats,
), {"kind": "analytical", "source": "Simply supported Euler-Bernoulli beam, uniform load",
    "derivation": ["delta_mid = 5 q L^4/(384 E I)", "theta_end = q L^3/(24 E I)", "M_mid = q L^2/8", "M(x) = q x (L - x)/2", "R = q L/2"]}, [
    exp("joint_displacement", "LIVE", "M", "UZ", ss_mid_defl(w), "m"),
    exp("joint_displacement", "LIVE", "A", "RY", ss_end_rot(w), "rad"),
    exp("joint_displacement", "LIVE", "B", "RY", -ss_end_rot(w), "rad"),
    exp("joint_reaction", "LIVE", "A", "FZ", w * Ls / 2, "N"),
    exp("joint_reaction", "LIVE", "B", "FZ", w * Ls / 2, "N"),
    exp("frame_station", "LIVE", "F1", "M3", w * Ls**2 / 8, "N*m", 1.0),
    exp("frame_station", "LIVE", "F2", "M3", w * Ls**2 / 8, "N*m", 0.0),
    exp("frame_station", "LIVE", "F1", "M3", w * 0.75 * (Ls - 0.75) / 2, "N*m", 0.25),
    exp("frame_station", "LIVE", "F1", "M3", w * 1.5 * (Ls - 1.5) / 2, "N*m", 0.5),
    exp("joint_displacement", "DEAD", "M", "UZ", ss_mid_defl(wd), "m"),
    exp("joint_reaction", "DEAD", "A", "FZ", wd * Ls / 2, "N"),
    exp("joint_displacement", "ULS", "M", "UZ", 1.2 * ss_mid_defl(wd) + 1.6 * ss_mid_defl(w), "m"),
    exp("joint_reaction", "ULS", "B", "FZ", (1.2 * wd + 1.6 * w) * Ls / 2, "N"),
    exp("frame_station", "ULS", "F2", "M3", (1.2 * wd + 1.6 * w) * Ls**2 / 8, "N*m", 0.0),
])

# ---------------------------------------------------------------- V-LIN-004
# Vertical cantilevers: default local axes and axis angle with I33 != I22.
Lc, Pc, I33, I22 = 3.0, 1000.0, 2e-4, 1e-4
secc = {"name": "C", "material": "STEEL", "area": 0.01, "i33": I33, "i22": I22, "j": 2e-4}
write("V-LIN-004", "Vertical cantilevers: default local axes and 90 deg axis angle", ["F01", "F02", "local-axes"], model(
    "V-LIN-004 vertical columns",
    [J("A0", 0, 0, 0, FIX), J("A1", 0, 0, Lc), J("B0", 5, 0, 0, FIX), J("B1", 5, 0, Lc)],
    [{"name": "CA", "i": "A0", "j": "A1", "section": "C"},
     {"name": "CB", "i": "B0", "j": "B1", "section": "C", "angle_deg": 90.0}],
    [secc], [{"name": "H"}],
    joint_loads=[{"pattern": "H", "joint": "A1", "values": [Pc, 0, 0, 0, 0, 0]},
                 {"pattern": "H", "joint": "B1", "values": [Pc, 0, 0, 0, 0, 0]}],
), {"kind": "analytical", "source": "Cantilever tip load; documented SAP2000 default axes for vertical members (local 2 = +X), oracle pending",
    "derivation": ["CA bends about local 3 (I33): u = P L^3/(3 E I33)", "CB (angle 90) bends about local 2 (I22): u = P L^3/(3 E I22)"]}, [
    exp("joint_displacement", "LC1", "A1", "UX", Pc * Lc**3 / (3 * E * I33), "m"),
    exp("joint_displacement", "LC1", "A1", "RY", Pc * Lc**2 / (2 * E * I33), "rad"),
    exp("joint_displacement", "LC1", "B1", "UX", Pc * Lc**3 / (3 * E * I22), "m"),
    exp("joint_displacement", "LC1", "B1", "RY", Pc * Lc**2 / (2 * E * I22), "rad"),
    exp("joint_reaction", "LC1", "A0", "MY", -Pc * Lc, "N*m"),
])

# ---------------------------------------------------------------- V-LIN-005
# Interior point load on a single simply supported element.
Lp, Pp, a = 4.0, 20_000.0, 1.0
b = Lp - a
RA = Pp * b / Lp
write("V-LIN-005", "Simply supported beam, interior point load", ["F06", "F08", "F18"], model(
    "V-LIN-005 point load at L/4",
    [J("A", 0, 0, 0, PIN), J("B", Lp, 0, 0, ROL)],
    [{"name": "F1", "i": "A", "j": "B", "section": "B"}],
    [SEC], [{"name": "PL"}],
    frame_loads=[{"pattern": "PL", "frame": "F1", "load": {"kind": "Point", "direction": "Gravity", "rel": a / Lp, "value": Pp}}],
), {"kind": "analytical", "source": "Simply supported beam with a concentrated load",
    "derivation": ["theta_A = P a b (L + b)/(6 E I L)", "theta_B = P a b (L + a)/(6 E I L)", "R_A = P b / L", "M(x<=a) = R_A x", "M(x>=a) = R_A x - P (x - a)"]}, [
    exp("joint_displacement", "LC1", "A", "RY", Pp * a * b * (Lp + b) / (6 * E * I * Lp), "rad"),
    exp("joint_displacement", "LC1", "B", "RY", -Pp * a * b * (Lp + a) / (6 * E * I * Lp), "rad"),
    exp("joint_reaction", "LC1", "A", "FZ", RA, "N"),
    exp("joint_reaction", "LC1", "B", "FZ", Pp * a / Lp, "N"),
    exp("frame_station", "LC1", "F1", "M3", RA * a, "N*m", 0.25),
    exp("frame_station", "LC1", "F1", "M3", RA * 2.0 - Pp * (2.0 - a), "N*m", 0.5),
    exp("frame_station", "LC1", "F1", "V2", -RA, "N", 0.0),
    exp("frame_station", "LC1", "F1", "V2", -(RA - Pp), "N", 0.5),
])

# ---------------------------------------------------------------- mechanisms
write("V-MECH-001", "Free body: no supports", ["F08", "stability"], model(
    "V-MECH-001 free body",
    [J("1", 0, 0, 0), J("2", 3, 0, 0)],
    [{"name": "F1", "i": "1", "j": "2", "section": "B"}],
    [SEC], [{"name": "TIP"}],
    joint_loads=[{"pattern": "TIP", "joint": "2", "values": [0, 0, -P, 0, 0, 0]}],
), {"kind": "analytical", "source": "Unsupported 3D body has 6 rigid-body modes", "derivation": ["nullity(K) = 6"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 6 (exact)"}])

write("V-MECH-002", "Simply supported beam with torsion unrestrained at both ends", ["F08", "stability"], model(
    "V-MECH-002 torsional mechanism",
    [J("A", 0, 0, 0, [True, True, True, False, False, False]), J("B", 6, 0, 0, ROL)],
    [{"name": "F1", "i": "A", "j": "B", "section": "B"}],
    [SEC], [{"name": "LIVE"}],
    frame_loads=[{"pattern": "LIVE", "frame": "F1", "load": {"kind": "Uniform", "direction": "Gravity", "value": w}}],
), {"kind": "analytical", "source": "Rigid rotation about the member axis is unrestrained", "derivation": ["nullity(K) = 1 (RX)"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 1 (exact)"},
                     {"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": " RX"}])

# Multi-element free body: plain pivot counts are unreliable here (decision
# 0005); the verified null-space analysis must give the exact nullity (0006).
gj, gf = [], []
for k in range(3):
    for j in range(3):
        for i in range(3):
            gj.append(J(f"N{i}{j}{k}", 4.0 * i, 4.0 * j, 3.0 * k))
            if k > 0:
                gf.append({"name": f"C{i}{j}{k}", "i": f"N{i}{j}{k-1}", "j": f"N{i}{j}{k}", "section": "B"})
            if i > 0:
                gf.append({"name": f"X{i}{j}{k}", "i": f"N{i-1}{j}{k}", "j": f"N{i}{j}{k}", "section": "B"})
            if j > 0:
                gf.append({"name": f"Y{i}{j}{k}", "i": f"N{i}{j-1}{k}", "j": f"N{i}{j}{k}", "section": "B"})
write("V-MECH-003", "Unsupported 3D frame (27 joints, 54 bars)", ["F08", "stability"], model(
    "V-MECH-003 free 3D frame",
    gj, gf, [SEC], [{"name": "H"}],
    joint_loads=[{"pattern": "H", "joint": "N222", "values": [1000.0, 0, 0, 0, 0, 0]}],
), {"kind": "analytical", "source": "Unsupported 3D body has 6 rigid-body modes", "derivation": ["nullity(K) = 6"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 6 (exact)"}])

# Same frame held only in translation at one joint: free rotation about it.
gj4 = json.loads(json.dumps(gj))
gj4[0]["restraint"] = [True, True, True, False, False, False]
write("V-MECH-004", "3D frame held in translation at a single joint", ["F08", "stability"], model(
    "V-MECH-004 frame pinned at one joint",
    gj4, gf, [SEC], [{"name": "H"}],
    joint_loads=[{"pattern": "H", "joint": "N222", "values": [1000.0, 0, 0, 0, 0, 0]}],
), {"kind": "analytical", "source": "A rigid body fixed at one point keeps its three rotations", "derivation": ["nullity(K) = 3"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 3 (exact)"}])

# Supported cantilever plus an unconnected floating bar: local mechanism.
write("V-MECH-005", "Supported cantilever plus an unconnected floating bar", ["F08", "stability"], model(
    "V-MECH-005 floating bar",
    [J("1", 0, 0, 0, FIX), J("2", 3, 0, 0), J("3", 0, 2, 0), J("4", 3, 2, 0)],
    [{"name": "F1", "i": "1", "j": "2", "section": "B"}, {"name": "F2", "i": "3", "j": "4", "section": "B"}],
    [SEC], [{"name": "TIP"}],
    joint_loads=[{"pattern": "TIP", "joint": "2", "values": [0, 0, -P, 0, 0, 0]}],
), {"kind": "analytical", "source": "The floating bar has 6 rigid-body modes; the cantilever is stable", "derivation": ["nullity(K) = 6"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 6 (exact)"}])

# ---------------------------------------------------------------- Timoshenko
G = E / (2 * (1 + NU))
STIM = {"name": "T", "material": "STEEL", "area": 0.01, "i33": 1e-4, "i22": 2e-4, "j": 2e-4, "as2": 0.004, "as3": 0.006}
SEB = dict(STIM, name="TEB", as2=0.0, as3=0.0)
Pt = 20_000.0


def tip(L, I, As):
    """Timoshenko cantilever tip deflection and rotation, tip load Pt."""
    shear = Pt * L / (G * As) if As > 0 else 0.0
    return Pt * L**3 / (3 * E * I) + shear, Pt * L**2 / (2 * E * I)


exp_t = []
for jn, L, sec in [("S", 1.0, STIM), ("L", 10.0, STIM), ("E", 1.0, SEB)]:
    dz, rz = tip(L, sec["i33"], sec["as2"])   # -Z load: local 2, I33, As2
    dy, ry = tip(L, sec["i22"], sec["as3"])   # +Y load: local -3, I22, As3
    exp_t += [
        exp("joint_displacement", "VERT", jn + "1", "UZ", -dz, "m"),
        exp("joint_displacement", "VERT", jn + "1", "RY", rz, "rad"),
        exp("joint_displacement", "HORZ", jn + "1", "UY", dy, "m"),
        exp("joint_displacement", "HORZ", jn + "1", "RZ", ry, "rad"),
    ]
tim_joints, tim_frames, tim_jl = [], [], []
for k, (jn, L, sec) in enumerate([("S", 1.0, STIM), ("L", 10.0, STIM), ("E", 1.0, SEB)]):
    y0 = 3.0 * k
    tim_joints += [J(jn + "0", 0, y0, 0, FIX), J(jn + "1", L, y0, 0)]
    tim_frames.append({"name": "F" + jn, "i": jn + "0", "j": jn + "1", "section": sec["name"]})
    tim_jl += [{"pattern": "VERT", "joint": jn + "1", "values": [0, 0, -Pt, 0, 0, 0]},
               {"pattern": "HORZ", "joint": jn + "1", "values": [0, Pt, 0, 0, 0, 0]}]
write("V-TIM-001", "Timoshenko cantilevers: short, long, and As = 0", ["F02-003", "F08"], model(
    "V-TIM-001 Timoshenko cantilevers",
    tim_joints, tim_frames, [STIM, SEB], [{"name": "VERT"}, {"name": "HORZ"}],
    joint_loads=tim_jl,
    cases=[{"type": "LinearStatic", "name": "VERT", "loads": [{"pattern": "VERT", "scale": 1.0}]},
           {"type": "LinearStatic", "name": "HORZ", "loads": [{"pattern": "HORZ", "scale": 1.0}]}],
    schema=2,
), {"kind": "analytical", "source": "Timoshenko cantilever with tip load; G = E/(2(1+nu))",
    "derivation": ["delta = P L^3/(3 E I) + P L/(G As)", "theta = P L^2/(2 E I) (shear does not rotate the section)",
                   "As = 0: shear deformation neglected (Euler-Bernoulli)"]}, exp_t)


def fixed_fixed_timoshenko(L, EI, GAs, P, a, q, n=4000, kb=None):
    """Beam clamped at A, downward point load P at a and downward uniform q.
    End B has its transverse displacement fixed and its rotation: fixed
    (kb=None), free (kb=0, moment release) or joined to the support by a
    rotational spring kb > 0 (adds 1/kb to the moment flexibility).
    Virtual work with composite Simpson integration (independent of the Rust
    flexibility formulas). Returns reactions, M(x) and the deflection at a.
    Sign rule: sagging moment positive; an upward force F at s > x gives
    M(x) = F (s - x), V(x) = -F; a ccw couple C at the right end gives M = C."""
    def M0(x):
        m = -q * (L - x) ** 2 / 2
        if x < a:
            m += -P * (a - x)
        return m

    def V0(x):
        v = q * (L - x)
        if x < a:
            v += P
        return v
    m1, v1 = (lambda x: L - x), (lambda x: -1.0)      # unit upward force at B
    m2, v2 = (lambda x: 1.0), (lambda x: 0.0)          # unit ccw couple at B
    ma, va = (lambda x: (a - x) if x < a else 0.0), (lambda x: -1.0 if x < a else 0.0)  # unit upward at a

    def integ(f):
        tot = 0.0
        for lo, hi in [(0.0, a), (a, L)]:
            h = (hi - lo) / n
            s_ = f(lo + 1e-15) + f(hi - 1e-15)
            for i in range(1, n):
                s_ += (4 if i % 2 else 2) * f(lo + i * h)
            tot += s_ * h / 3
        return tot

    def w(Ma, Va, Mb, Vb):
        return integ(lambda x: Ma(x) * Mb(x) / EI + Va(x) * Vb(x) / GAs)
    d11, d12, d22 = w(m1, v1, m1, v1), w(m1, v1, m2, v2), w(m2, v2, m2, v2)
    d10, d20 = w(M0, V0, m1, v1), w(M0, V0, m2, v2)
    if kb == 0:
        X1, X2 = -d10 / d11, 0.0
    else:
        if kb is not None:
            d22 += 1.0 / kb
        det = d11 * d22 - d12 * d12
        X1 = -(d22 * d10 - d12 * d20) / det
        X2 = -(-d12 * d10 + d11 * d20) / det
    M = lambda x: M0(x) + X1 * m1(x) + X2 * m2(x)
    V = lambda x: V0(x) + X1 * v1(x) + X2 * v2(x)
    up_at_a = w(M, V, ma, va)                          # upward deflection at a
    RA = P + q * L - X1
    MA = P * a + q * L * L / 2 - X1 * L - X2           # ccw support moment at A
    return {"RA": RA, "MA": MA, "RB": X1, "MB": X2, "down_a": -up_at_a, "M": M}


Lf, af, Pf, qf = 2.0, 0.6, 50_000.0, 20_000.0
SFF = {"name": "D", "material": "STEEL", "area": 0.02, "i33": 2e-4, "i22": 1e-4, "j": 1e-4, "as2": 0.01, "as3": 0.01}
ref = fixed_fixed_timoshenko(Lf, E * SFF["i33"], G * SFF["as2"], Pf, af, qf)
ref_eb = fixed_fixed_timoshenko(Lf, E * SFF["i33"], 1e30, Pf, af, qf)
# Beam 1: one element with the point load in the span (tests fixed-end forces).
# Beam 2: two elements with a joint under the load (tests deflection).
ff_joints = [J("A1", 0, 0, 0, FIX), J("B1", Lf, 0, 0, FIX),
             J("A2", 0, 4, 0, FIX), J("C2", af, 4, 0), J("B2", Lf, 4, 0, FIX)]
ff_frames = [{"name": "G1", "i": "A1", "j": "B1", "section": "D"},
             {"name": "G2a", "i": "A2", "j": "C2", "section": "D"},
             {"name": "G2b", "i": "C2", "j": "B2", "section": "D"}]
ff_fl = [{"pattern": "L", "frame": "G1", "load": {"kind": "Point", "direction": "Gravity", "rel": af / Lf, "value": Pf}},
         {"pattern": "L", "frame": "G1", "load": {"kind": "Uniform", "direction": "Gravity", "value": qf}},
         {"pattern": "L", "frame": "G2a", "load": {"kind": "Uniform", "direction": "Gravity", "value": qf}},
         {"pattern": "L", "frame": "G2b", "load": {"kind": "Uniform", "direction": "Gravity", "value": qf}}]
exp_ff = []
for a_, b_ in [("A1", "B1"), ("A2", "B2")]:
    exp_ff += [exp("joint_reaction", "LC1", a_, "FZ", ref["RA"], "N"),
               exp("joint_reaction", "LC1", a_, "MY", -ref["MA"], "N*m"),
               exp("joint_reaction", "LC1", b_, "FZ", ref["RB"], "N"),
               exp("joint_reaction", "LC1", b_, "MY", -ref["MB"], "N*m")]
exp_ff.append(exp("joint_displacement", "LC1", "C2", "UZ", -ref["down_a"], "m"))
write("V-TIM-002", "Clamped-clamped deep beam (Phi ~ 0.16): point + uniform load", ["F02-003", "F06-003", "F06-004", "F08"], model(
    "V-TIM-002 clamped deep beam",
    ff_joints, ff_frames, [SFF], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "C2", "values": [0, 0, -Pf, 0, 0, 0]}],
    frame_loads=ff_fl, schema=2,
), {"kind": "analytical", "source": "Force method with virtual work (bending + shear), Simpson integration in tools/gen_cases.py",
    "derivation": ["redundants V_B, M_B from compatibility", "deflection at the load by the unit-load method",
                   f"Euler-Bernoulli would give R_A = {ref_eb['RA']:.3f} N, M_A = {ref_eb['MA']:.3f} N m, deflection {ref_eb['down_a']:.6e} m",
                   f"Timoshenko: R_A = {ref['RA']:.3f} N, M_A = {ref['MA']:.3f} N m, deflection {ref['down_a']:.6e} m"]}, exp_ff)

# ---------------------------------------------------------------- releases
Lr, ar, Pr, qr = 4.0, 1.5, 40_000.0, 10_000.0
SR = {"name": "R", "material": "STEEL", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4, "as2": 0.004, "as3": 0.004}
EIr, GAr = E * SR["i33"], G * SR["as2"]
kspr = 5.0e6   # N m / rad
rel_pin_j = {"j": [False, False, False, False, False, True]}
rel_spr_j = {"j": [False, False, False, False, False, True], "j_springs": [0, 0, 0, 0, 0, kspr]}
rel_ss = {"i": [False, False, False, False, False, True], "j": [False, False, False, False, False, True]}
refs = {"H1": fixed_fixed_timoshenko(Lr, EIr, GAr, Pr, ar, qr, kb=0),
        "H2": fixed_fixed_timoshenko(Lr, EIr, GAr, Pr, ar, qr, kb=kspr)}
# Simply supported by releasing M3 at both ends: statically determinate.
RB3 = (Pr * ar + qr * Lr * Lr / 2) / Lr
RA3 = Pr + qr * Lr - RB3
M3ss = lambda x: RA3 * x - qr * x * x / 2 - (Pr * (x - ar) if x > ar else 0.0)
refs["H3"] = {"RA": RA3, "MA": 0.0, "RB": RB3, "MB": 0.0, "M": M3ss}
rj, rf, rfl, exp_r = [], [], [], []
for k, (nm, rel) in enumerate([("H1", rel_pin_j), ("H2", rel_spr_j), ("H3", rel_ss)]):
    y0 = 3.0 * k
    rj += [J(nm + "A", 0, y0, 0, FIX), J(nm + "B", Lr, y0, 0, FIX)]
    rf.append({"name": nm, "i": nm + "A", "j": nm + "B", "section": "R", "releases": rel})
    rfl += [{"pattern": "L", "frame": nm, "load": {"kind": "Point", "direction": "Gravity", "rel": ar / Lr, "value": Pr}},
            {"pattern": "L", "frame": nm, "load": {"kind": "Uniform", "direction": "Gravity", "value": qr}}]
    r = refs[nm]
    exp_r += [exp("joint_reaction", "LC1", nm + "A", "FZ", r["RA"], "N"),
              exp("joint_reaction", "LC1", nm + "A", "MY", -r["MA"], "N*m"),
              exp("joint_reaction", "LC1", nm + "B", "FZ", r["RB"], "N"),
              exp("joint_reaction", "LC1", nm + "B", "MY", -r["MB"], "N*m")]
    for rel_ in (0.0, 0.5, 1.0):
        exp_r.append(exp("frame_station", "LC1", nm, "M3", r["M"](rel_ * Lr), "N*m", rel_))
write("V-REL-001", "End releases and partial fixity on beams between clamped joints", ["F04-003", "F02-003", "F06-003", "F06-004"], model(
    "V-REL-001 released beams",
    rj, rf, [SR], [{"name": "L"}], frame_loads=rfl, schema=2,
), {"kind": "analytical", "source": "Force method with virtual work (bending + shear); spring adds 1/k to the moment flexibility; simply supported case by statics",
    "derivation": ["H1: M3 released at J (fixed-pinned)", f"H2: M3 spring k = {kspr} N m/rad at J", "H3: M3 released at both ends (simply supported)"]}, exp_r)

# Two-bar truss made of frame members with releases.
Ct = (2.0, 0.0, 3.0)
Ft = (10_000.0, 0.0, -50_000.0)
L13 = math.sqrt(13.0)
e1, e2 = (2 / L13, 0.0, 3 / L13), (-2 / L13, 0.0, 3 / L13)
# N1 e1 + N2 e2 = F (x, z):  [[e1x, e2x], [e1z, e2z]] [N1, N2] = [Fx, Fz]
det_t = e1[0] * e2[2] - e2[0] * e1[2]
N1 = (Ft[0] * e2[2] - e2[0] * Ft[2]) / det_t
N2 = (e1[0] * Ft[2] - Ft[0] * e1[2]) / det_t
At = 0.002
def unit_forces(fx, fz):
    return ((fx * e2[2] - e2[0] * fz) / det_t, (e1[0] * fz - fx * e1[2]) / det_t)
n1x, n2x = unit_forces(1.0, 0.0)
n1z, n2z = unit_forces(0.0, 1.0)
ux = (N1 * n1x + N2 * n2x) * L13 / (E * At)
uz = (N1 * n1z + N2 * n2z) * L13 / (E * At)
ST = {"name": "TR", "material": "STEEL", "area": At, "i33": 1e-6, "i22": 1e-6, "j": 1e-6}
truss_rel = {"i": [False, False, False, True, True, True], "j": [False, False, False, False, True, True]}
# Two pinned bars give C no stiffness out of their plane, so UY is restrained
# there; without it, the model is a mechanism (V-MECH-011, decision 0025).
write("V-REL-002", "Two-bar truss built from frame members with releases", ["F04-003", "F08"], model(
    "V-REL-002 released truss",
    [J("A", 0, 0, 0, FIX), J("B", 4, 0, 0, FIX), J("C", *Ct, [False, True, False, True, True, True])],
    [{"name": "T1", "i": "A", "j": "C", "section": "TR", "releases": truss_rel},
     {"name": "T2", "i": "B", "j": "C", "section": "TR", "releases": truss_rel}],
    [ST], [{"name": "F"}],
    joint_loads=[{"pattern": "F", "joint": "C", "values": [Ft[0], 0, Ft[2], 0, 0, 0]}], schema=2,
), {"kind": "analytical", "source": "Joint equilibrium and virtual work for a pin-jointed truss",
    "derivation": ["N1 e1 + N2 e2 = F at the apex", "u = sum N n L / (E A)", "moments released: zero end moments and zero support moments"]}, [
    exp("frame_station", "LC1", "T1", "P", N1, "N", 0.5),
    exp("frame_station", "LC1", "T2", "P", N2, "N", 0.5),
    exp("frame_station", "LC1", "T1", "M3", 0.0, "N*m", 0.0),
    exp("frame_station", "LC1", "T1", "M2", 0.0, "N*m", 0.5),
    exp("joint_displacement", "LC1", "C", "UX", ux, "m"),
    exp("joint_displacement", "LC1", "C", "UZ", uz, "m"),
    exp("joint_reaction", "LC1", "A", "FX", -N1 * e1[0], "N"),
    exp("joint_reaction", "LC1", "A", "FZ", -N1 * e1[2], "N"),
    exp("joint_reaction", "LC1", "B", "FZ", -N2 * e2[2], "N"),
    exp("joint_reaction", "LC1", "A", "MY", 0.0, "N*m"),
    exp("joint_reaction", "LC1", "B", "MY", 0.0, "N*m"),
    exp("joint_reaction", "LC1", "C", "MY", 0.0, "N*m"),
])

# Cantilever pinned at its support by a release: mechanism of nullity 1.
write("V-MECH-006", "Cantilever with M3 released at the clamped end", ["F04-003", "F08", "stability"], model(
    "V-MECH-006 released cantilever",
    [J("1", 0, 0, 0, FIX), J("2", 3, 0, 0)],
    [{"name": "F1", "i": "1", "j": "2", "section": "B", "releases": {"i": [False, False, False, False, False, True]}}],
    [SEC], [{"name": "TIP"}],
    joint_loads=[{"pattern": "TIP", "joint": "2", "values": [0, 0, -P, 0, 0, 0]}], schema=2,
), {"kind": "analytical", "source": "A bar pinned at one end rotates freely in the 1-2 plane", "derivation": ["nullity(K) = 1"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 1 (exact)"},
                     {"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "moves 1/2 joints"}])

# ---------------------------------------------------------------- offsets
Lo, ao, eo, Po = 3.0, 0.5, 0.4, 10_000.0
EIo = E * I
SOS = dict(SR, name="RS")


def lin(a, b):
    return tuple(p + q for p, q in zip(a, b))


def offset_tip(EI, GAs=None):
    """Cantilever of flexible length Lo, then a rigid arm ao carrying Po down.
    The element end sees force Po and moment Po ao. Returns the joint deflection
    (magnitude) and rotation."""
    shear = Po * Lo / GAs if GAs else 0.0
    d_end = Po * Lo**3 / (3 * EI) + Po * ao * Lo**2 / (2 * EI) + shear
    th = Po * Lo**2 / (2 * EI) + Po * ao * Lo / EI
    return d_end + th * ao, th


dA, thA = offset_tip(EIo)
dS, thS = offset_tip(EIo, G * SOS["as2"])
co = 1 / math.sqrt(2)
# Eccentric axial load. Both joints lie on the X axis and the element runs
# parallel to it, eo above. The end J sees the axial force and My = -eo Po.
uxE = Po * Lo / (E * A) + eo**2 * Po * Lo / EIo
uzE = eo * Po * Lo**2 / (2 * EIo)
ryE = -eo * Po * Lo / EIo
off_cases = [{"type": "LinearStatic", "name": n, "loads": [{"pattern": n, "scale": 1.0}]} for n in ["TIP", "ROT", "ECC"]]
write("V-OFF-001", "Rigid end offsets: tip arm, plan rotation, eccentric axial load", ["F04-004", "F08", "F18"], model(
    "V-OFF-001 rigid end offsets",
    [J("T0", 0, 0, 0, FIX), J("T1", Lo + ao, 0, 0),
     J("R0", 0, 8, 0, FIX), J("R1", (Lo + ao) * co, 8 + (Lo + ao) * co, 0),
     J("E0", 0, 24, 0, FIX), J("E1", Lo, 24, 0)],
    [{"name": "FT", "i": "T0", "j": "T1", "section": "B", "offsets": {"j": [-ao, 0, 0]}},
     {"name": "FR", "i": "R0", "j": "R1", "section": "B", "offsets": {"j": [-ao * co, -ao * co, 0]}},
     {"name": "FE", "i": "E0", "j": "E1", "section": "B", "offsets": {"i": [0, 0, eo], "j": [0, 0, eo]}}],
    [SEC], [{"name": n} for n in ["TIP", "ROT", "ECC"]],
    joint_loads=[{"pattern": "TIP", "joint": "T1", "values": [0, 0, -Po, 0, 0, 0]},
                 {"pattern": "ROT", "joint": "R1", "values": [0, 0, -Po, 0, 0, 0]},
                 {"pattern": "ECC", "joint": "E1", "values": [Po, 0, 0, 0, 0, 0]}],
    cases=off_cases, schema=3,
), {"kind": "analytical", "source": "Cantilever under end force and moment, plus rigid-arm kinematics u_joint = u_end + theta x r",
    "derivation": ["d_end = P L^3/(3 E I) + P a L^2/(2 E I) [+ P L/(G As)]", "theta = P L^2/(2 E I) + P a L/(E I)", "d_joint = d_end + theta a",
                   "eccentric: N = P, My = -e P, u_joint = P L/(E A) + e^2 P L/(E I), and the support moment about the joint line is 0"]}, [
    exp("joint_displacement", "TIP", "T1", "UZ", -dA, "m"),
    exp("joint_displacement", "TIP", "T1", "RY", thA, "rad"),
    exp("joint_reaction", "TIP", "T0", "FZ", Po, "N"),
    exp("joint_reaction", "TIP", "T0", "MY", -Po * (Lo + ao), "N*m"),
    exp("frame_station", "TIP", "FT", "M3", -Po * (Lo + ao), "N*m", 0.0),
    exp("frame_station", "TIP", "FT", "M3", -Po * (Lo / 2 + ao), "N*m", 0.5),
    exp("frame_station", "TIP", "FT", "M3", -Po * ao, "N*m", 1.0),
    exp("frame_station", "TIP", "FT", "V2", -Po, "N", 0.5),
    exp("external_work", "TIP", "", "", Po * dA / 2, "J"),
    exp("joint_displacement", "ROT", "R1", "UZ", -dA, "m"),
    exp("joint_displacement", "ROT", "R1", "RX", -thA * co, "rad"),
    exp("joint_displacement", "ROT", "R1", "RY", thA * co, "rad"),
    exp("joint_reaction", "ROT", "R0", "MX", Po * (Lo + ao) * co, "N*m"),
    exp("joint_reaction", "ROT", "R0", "MY", -Po * (Lo + ao) * co, "N*m"),
    exp("joint_displacement", "ECC", "E1", "UX", uxE, "m"),
    exp("joint_displacement", "ECC", "E1", "UZ", uzE, "m"),
    exp("joint_displacement", "ECC", "E1", "RY", ryE, "rad"),
    exp("joint_reaction", "ECC", "E0", "FX", -Po, "N"),
    exp("joint_reaction", "ECC", "E0", "MY", 0.0, "N*m"),
    exp("joint_reaction", "ECC", "E0", "FZ", 0.0, "N"),
    exp("frame_station", "ECC", "FE", "P", Po, "N", 0.5),
    exp("frame_station", "ECC", "FE", "M3", eo * Po, "N*m", 0.0),
    exp("frame_station", "ECC", "FE", "M3", eo * Po, "N*m", 1.0),
    exp("frame_station", "ECC", "FE", "V2", 0.0, "N", 0.5),
    exp("external_work", "ECC", "", "", Po * uxE / 2, "J"),
])

# Apart from V-OFF-001 because OpenSees' Timoshenko element ignores the arm of
# its joint offsets, and one such bar would leave the whole model not comparable.
write("V-OFF-003", "Rigid end offset with shear deformation", ["F04-004", "F02-003"], model(
    "V-OFF-003 offset on a shear-deformable bar",
    [J("S0", 0, 0, 0, FIX), J("S1", Lo + ao, 0, 0)],
    [{"name": "FS", "i": "S0", "j": "S1", "section": "RS", "offsets": {"j": [-ao, 0, 0]}}],
    [SOS], [{"name": "TIM"}],
    joint_loads=[{"pattern": "TIM", "joint": "S1", "values": [0, 0, -Po, 0, 0, 0]}],
    schema=3,
), {"kind": "analytical", "source": "Same as V-OFF-001 with the shear term of the cantilever",
    "derivation": ["d_end = P L^3/(3 E I) + P a L^2/(2 E I) + P L/(G As)", "theta = P L^2/(2 E I) + P a L/(E I)", "d_joint = d_end + theta a"]}, [
    exp("joint_displacement", "LC1", "S1", "UZ", -dS, "m"),
    exp("joint_displacement", "LC1", "S1", "RY", thS, "rad"),
    exp("joint_reaction", "LC1", "S0", "FZ", Po, "N"),
    exp("joint_reaction", "LC1", "S0", "MY", -Po * (Lo + ao), "N*m"),
])

# Span loads act on the flexible length only, and the joints take the arms.
Lc2, ac2, qc2 = 4.0, 0.6, 12_000.0
Rc2 = qc2 * Lc2 / 2
Mf2 = qc2 * Lc2**2 / 12
off2 = {"i": [ac2, 0, 0], "j": [-ac2, 0, 0]}
write("V-OFF-002", "Offsets with span load: clamped and simply supported flexible length", ["F04-004", "F04-003", "F06-003"], model(
    "V-OFF-002 offsets and releases under uniform load",
    [J("A", 0, 0, 0, FIX), J("B", Lc2 + 2 * ac2, 0, 0, FIX), J("C", 0, 5, 0, FIX), J("D", Lc2 + 2 * ac2, 5, 0, FIX)],
    [{"name": "G1", "i": "A", "j": "B", "section": "B", "offsets": off2},
     {"name": "G2", "i": "C", "j": "D", "section": "B", "offsets": off2,
      "releases": {"i": [False, False, False, False, False, True], "j": [False, False, False, False, False, True]}}],
    [SEC], [{"name": "Q"}],
    frame_loads=[{"pattern": "Q", "frame": f, "load": {"kind": "Uniform", "direction": "Gravity", "value": qc2}} for f in ["G1", "G2"]],
    schema=3,
), {"kind": "analytical", "source": "Fixed-end and simply supported beam of length L, with rigid arms a to the supports",
    "derivation": ["R = q L/2", "clamped: M_end = q L^2/12, M_mid = q L^2/24, M_support = M_end + R a",
                   "released: M_end = 0, M_mid = q L^2/8, M_support = R a"]}, [
    exp("joint_reaction", "LC1", "A", "FZ", Rc2, "N"),
    exp("joint_reaction", "LC1", "A", "MY", -(Mf2 + Rc2 * ac2), "N*m"),
    exp("joint_reaction", "LC1", "B", "MY", Mf2 + Rc2 * ac2, "N*m"),
    exp("frame_station", "LC1", "G1", "M3", -Mf2, "N*m", 0.0),
    exp("frame_station", "LC1", "G1", "M3", qc2 * Lc2**2 / 24, "N*m", 0.5),
    exp("joint_reaction", "LC1", "C", "FZ", Rc2, "N"),
    exp("joint_reaction", "LC1", "C", "MY", -Rc2 * ac2, "N*m"),
    exp("joint_reaction", "LC1", "D", "MY", Rc2 * ac2, "N*m"),
    exp("frame_station", "LC1", "G2", "M3", 0.0, "N*m", 0.0),
    exp("frame_station", "LC1", "G2", "M3", qc2 * Lc2**2 / 8, "N*m", 0.5),
])

# ---------------------------------------------------------------- diaphragms


def solve3(a, b):
    """Gauss elimination with partial pivoting for a 3x3 system."""
    m = [list(r) + [v] for r, v in zip(a, b)]
    for i in range(3):
        p = max(range(i, 3), key=lambda r: abs(m[r][i]))
        m[i], m[p] = m[p], m[i]
        for r in range(i + 1, 3):
            f = m[r][i] / m[i][i]
            m[r] = [x - f * y for x, y in zip(m[r], m[i])]
    x = [0.0] * 3
    for i in (2, 1, 0):
        x[i] = (m[i][3] - sum(m[i][k] * x[k] for k in range(i + 1, 3))) / m[i][i]
    return x


def rigid_floor(cols, loads):
    """Floor on independent columns. `cols`: (a, b, ka, kb, kt) about the
    reference, loads: (a, b, Fa, Fb, Mn). Unknowns (ua, ub, th) with
    u_a(col) = ua - th b, u_b(col) = ub + th a; the matrix comes from the strain
    energy of the columns, the load vector from virtual work."""
    K = [[0.0] * 3 for _ in range(3)]
    for a_, b_, ka, kb, kt in cols:
        K[0][0] += ka
        K[0][2] += -ka * b_
        K[1][1] += kb
        K[1][2] += kb * a_
        K[2][2] += ka * b_**2 + kb * a_**2 + kt
    K[2][0], K[2][1] = K[0][2], K[1][2]
    F = [0.0] * 3
    for a_, b_, fa, fb, mn in loads:
        F[0] += fa
        F[1] += fb
        F[2] += mn - b_ * fa + a_ * fb
    return solve3(K, F)


Hd = 3.0
C1 = {"name": "C1", "material": "STEEL", "area": 0.02, "i33": 2e-4, "i22": 1e-4, "j": 1e-4}
C2 = {"name": "C2", "material": "STEEL", "area": 0.02, "i33": 1e-4, "i22": 3e-4, "j": 2e-4}
# Reference joint M is not over the stiffness center and has no elements. Its
# UZ, RX and RY are not tied by the diaphragm and have no stiffness: restrained.
xm, ym = 2.5, 1.5
cols1 = [("1", 0.0, 0.0, C1), ("2", 6.0, 0.0, C2), ("3", 6.0, 4.0, C1), ("4", 0.0, 4.0, C2)]
Fx1, Fy3, Mz1 = 80_000.0, -30_000.0, 50_000.0
# Vertical member: local 2 = +X, 3 = +Y, so UX bends with I33 and UY with I22.
props1 = [(x - xm, y - ym, 3 * E * s["i33"] / Hd**3, 3 * E * s["i22"] / Hd**3, G * s["j"] / Hd) for _, x, y, s in cols1]
ux1, uy1, th1 = rigid_floor(props1, [(0.0, 0.0, Fx1, 0.0, Mz1), (6.0 - xm, 4.0 - ym, 0.0, Fy3, 0.0)])
exp_d1 = [exp("joint_displacement", "LC1", "M", "UX", ux1, "m"),
          exp("joint_displacement", "LC1", "M", "UY", uy1, "m"),
          exp("joint_displacement", "LC1", "M", "RZ", th1, "rad")]
work1 = 0.0
for (nm, x, y, s), (a_, b_, ka, kb, kt) in zip(cols1, props1):
    ua, ub = ux1 - th1 * b_, uy1 + th1 * a_
    Vx, Vy = ka * ua, kb * ub
    exp_d1 += [exp("joint_displacement", "LC1", "T" + nm, "UX", ua, "m"),
               exp("joint_displacement", "LC1", "T" + nm, "UY", ub, "m"),
               exp("joint_displacement", "LC1", "T" + nm, "RZ", th1, "rad"),
               exp("joint_displacement", "LC1", "T" + nm, "UZ", 0.0, "m"),
               exp("joint_displacement", "LC1", "T" + nm, "RY", Vx * Hd**2 / (2 * E * s["i33"]), "rad"),
               exp("joint_displacement", "LC1", "T" + nm, "RX", -Vy * Hd**2 / (2 * E * s["i22"]), "rad"),
               exp("joint_reaction", "LC1", "B" + nm, "FX", -Vx, "N"),
               exp("joint_reaction", "LC1", "B" + nm, "FY", -Vy, "N"),
               exp("joint_reaction", "LC1", "B" + nm, "MY", -Vx * Hd, "N*m"),
               exp("joint_reaction", "LC1", "B" + nm, "MX", Vy * Hd, "N*m"),
               exp("joint_reaction", "LC1", "B" + nm, "MZ", -kt * th1, "N*m")]
work1 = 0.5 * (Fx1 * ux1 + Mz1 * th1 + Fy3 * (uy1 + th1 * (6.0 - xm)))
exp_d1.append(exp("external_work", "LC1", "", "", work1, "J"))
write("V-DIA-001", "Rigid floor on unequal cantilever columns: eccentric plan loads", ["F04-005", "F08"], model(
    "V-DIA-001 rigid floor on four columns",
    [J("M", xm, ym, Hd, [False, False, True, True, True, False])]
    + [J("B" + nm, x, y, 0, FIX) for nm, x, y, _ in cols1] + [J("T" + nm, x, y, Hd) for nm, x, y, _ in cols1],
    [{"name": "C" + nm, "i": "B" + nm, "j": "T" + nm, "section": s["name"]} for nm, _, _, s in cols1],
    [C1, C2], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "M", "values": [Fx1, 0, 0, 0, 0, Mz1]},
                 {"pattern": "L", "joint": "T3", "values": [0, Fy3, 0, 0, 0, 0]}],
    schema=3,
    constraints=[{"kind": "Diaphragm", "name": "D1", "axis": "Z", "joints": ["M", "T1", "T2", "T3", "T4"]}],
), {"kind": "analytical", "source": "Three-DOF rigid floor from the strain energy of cantilever columns (3 E I / H^3, G J / H), solved in tools/gen_cases.py",
    "derivation": ["u_col = u - theta (y - ym), v_col = v + theta (x - xm)", "K q = F, with F from virtual work",
                   "base reactions from cantilever statics", "top RX and RY are free: not tied by the diaphragm"]}, exp_d1)

# Shear building: floor RX and RY restrained, so columns bend in double curvature.
xp, yp = 3.0, 2.0
plan = [("1", -xp, -yp), ("2", xp, -yp), ("3", xp, yp), ("4", -xp, yp)]
kx2, ky2, kt2 = 12 * E * C1["i33"] / Hd**3, 12 * E * C1["i22"] / Hd**3, G * C1["j"] / Hd
Kx2, Ky2 = 4 * kx2, 4 * ky2
Kth2 = sum(kx2 * b_**2 + ky2 * a_**2 + kt2 for _, a_, b_ in plan)
Fa, Fb = 60_000.0, 45_000.0
Ttop = -(-yp) * Fa            # F = Fa along X at floor 2, corner 1 (r = (-xp, -yp))
Tlow = xp * Fb                # F = Fb along Y at floor 1, corner 3 (r = (xp, yp))
ux_f1, uy_f1, th_f1 = Fa / Kx2, Fb / Ky2, (Tlow + Ttop) / Kth2
ux_f2, uy_f2, th_f2 = ux_f1 + Fa / Kx2, uy_f1, th_f1 + Ttop / Kth2
FLOOR = [False, False, False, True, True, False]
jj = [J(f"G{n}", xp + a_, yp + b_, 0, FIX) for n, a_, b_ in plan]
ff2, exp_d2 = [], []
for lev, (ux0, uy0, th0, z) in {"A": (ux_f1, uy_f1, th_f1, Hd), "B": (ux_f2, uy_f2, th_f2, 2 * Hd)}.items():
    below = "G" if lev == "A" else "A"
    for n, a_, b_ in plan:
        jj.append(J(f"{lev}{n}", xp + a_, yp + b_, z, FLOOR))
        ff2.append({"name": f"C{lev}{n}", "i": f"{below}{n}", "j": f"{lev}{n}", "section": "C1"})
        exp_d2 += [exp("joint_displacement", "LC1", f"{lev}{n}", "UX", ux0 - th0 * b_, "m"),
                   exp("joint_displacement", "LC1", f"{lev}{n}", "UY", uy0 + th0 * a_, "m"),
                   exp("joint_displacement", "LC1", f"{lev}{n}", "RZ", th0, "rad"),
                   exp("joint_displacement", "LC1", f"{lev}{n}", "UZ", 0.0, "m")]
for n, a_, b_ in plan:
    Vx, Vy = kx2 * (ux_f1 - th_f1 * b_), ky2 * (uy_f1 + th_f1 * a_)
    exp_d2 += [exp("joint_reaction", "LC1", f"G{n}", "FX", -Vx, "N"),
               exp("joint_reaction", "LC1", f"G{n}", "FY", -Vy, "N"),
               exp("joint_reaction", "LC1", f"G{n}", "MY", -Vx * Hd / 2, "N*m"),
               exp("joint_reaction", "LC1", f"G{n}", "MX", Vy * Hd / 2, "N*m"),
               exp("joint_reaction", "LC1", f"G{n}", "MZ", -kt2 * th_f1, "N*m")]
write("V-DIA-002", "Two-storey shear building with eccentric loads on corner joints", ["F04-005", "F08"], model(
    "V-DIA-002 two-storey shear building",
    jj, ff2, [C1], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "B1", "values": [Fa, 0, 0, 0, 0, 0]},
                 {"pattern": "L", "joint": "A3", "values": [0, Fb, 0, 0, 0, 0]}],
    schema=3,
    constraints=[{"kind": "Diaphragm", "name": "FA", "joints": [f"A{n}" for n, _, _ in plan]},
                 {"kind": "Diaphragm", "name": "FB", "joints": [f"B{n}" for n, _, _ in plan]}],
), {"kind": "analytical", "source": "Shear building: storey shear and torque over storey stiffness (12 E I / H^3, G J / H), about the plan center",
    "derivation": ["drift = storey shear / sum(k)", "storey twist = storey torque / sum(k r^2 + G J / H)",
                   "the plan is doubly symmetric, so translation and twist are uncoupled about its center", "base moment = V H / 2"]}, exp_d2)

# Same formula for planes normal to X and Y: (a, b, n) is right-handed.
SQ = {"name": "SQ", "material": "STEEL", "area": 0.02, "i33": 2e-4, "i22": 2e-4, "j": 1e-4}
kq, ktq = 3 * E * SQ["i33"] / Hd**3, G * SQ["j"] / Hd
pts3 = [(0.0, 0.0), (5.0, 0.0), (5.0, 2.0), (0.0, 3.0)]
Fa3, Mn3 = 40_000.0, 25_000.0
ua3, ub3, th3 = rigid_floor([(a_, b_, kq, kq, ktq) for a_, b_ in pts3], [(0.0, 0.0, Fa3, 0.0, 0.0), (5.0, 2.0, 0.0, 0.0, Mn3)])
jj3, ff3, jl3, con3, exp_d3 = [], [], [], [], []
AX = "XYZ"
for n_, shift in [(0, 0.0), (1, 40.0)]:
    a_i, b_i = (n_ + 1) % 3, (n_ + 2) % 3
    names = []
    for k_, (a_, b_) in enumerate(pts3):
        base, top = [shift, shift, shift], [shift, shift, shift]
        base[a_i] += a_
        base[b_i] += b_
        top[a_i] += a_
        top[b_i] += b_
        top[n_] += Hd
        tag = AX[n_]
        jj3 += [J(f"{tag}B{k_}", *base, FIX), J(f"{tag}T{k_}", *top)]
        ff3.append({"name": f"{tag}C{k_}", "i": f"{tag}B{k_}", "j": f"{tag}T{k_}", "section": "SQ"})
        names.append(f"{tag}T{k_}")
        ua_, ub_ = ua3 - th3 * b_, ub3 + th3 * a_
        exp_d3 += [exp("joint_displacement", "LC1", f"{tag}T{k_}", "U" + AX[a_i], ua_, "m"),
                   exp("joint_displacement", "LC1", f"{tag}T{k_}", "U" + AX[b_i], ub_, "m"),
                   exp("joint_displacement", "LC1", f"{tag}T{k_}", "R" + AX[n_], th3, "rad"),
                   exp("joint_displacement", "LC1", f"{tag}T{k_}", "U" + AX[n_], 0.0, "m"),
                   exp("joint_reaction", "LC1", f"{tag}B{k_}", "F" + AX[a_i], -kq * ua_, "N"),
                   exp("joint_reaction", "LC1", f"{tag}B{k_}", "F" + AX[b_i], -kq * ub_, "N"),
                   exp("joint_reaction", "LC1", f"{tag}B{k_}", "M" + AX[n_], -ktq * th3, "N*m")]
    con3.append({"kind": "Diaphragm", "name": f"D{AX[n_]}", "axis": AX[n_], "joints": names})
    fv = [0.0] * 6
    fv[a_i] = Fa3
    mv = [0.0] * 6
    mv[3 + n_] = Mn3
    jl3 += [{"pattern": "L", "joint": names[0], "values": fv}, {"pattern": "L", "joint": names[2], "values": mv}]
write("V-DIA-003", "Rigid floors normal to X and to Y: same closed form as the Z case", ["F04-005"], model(
    "V-DIA-003 diaphragms normal to X and Y",
    jj3, ff3, [SQ], [{"name": "L"}], joint_loads=jl3, schema=3, constraints=con3,
), {"kind": "analytical", "source": "Three-DOF rigid floor with axes (a, b, n) right-handed; square section, so local axes do not matter",
    "derivation": ["u_a = ua - theta b, u_b = ub + theta a", "k = 3 E I / H^3, kt = G J / H", "reference is the first joint, with a = b = 0"]}, exp_d3)

# Columns pinned at the base: the floor can sway in both plan directions, but
# torsion of the columns holds its rotation. Each column keeps a rigid rotation.
write("V-MECH-007", "Rigid floor on columns pinned at the base: sway mechanism", ["F04-005", "F04-003", "F08", "stability"], model(
    "V-MECH-007 sway mechanism under a diaphragm",
    [J("B" + nm, x, y, 0, FIX) for nm, x, y, _ in cols1] + [J("T" + nm, x, y, Hd) for nm, x, y, _ in cols1],
    [{"name": "C" + nm, "i": "B" + nm, "j": "T" + nm, "section": "C1",
      "releases": {"i": [False, False, False, False, True, True]}} for nm, _, _, _ in cols1],
    [C1], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "T1", "values": [Fx1, 0, 0, 0, 0, 0]}],
    schema=3,
    constraints=[{"kind": "Diaphragm", "name": "D1", "joints": ["T1", "T2", "T3", "T4"]}],
), {"kind": "analytical", "source": "Pinned-base bars rotate rigidly; the floor translates in X and Y, its rotation is held by column torsion",
    "derivation": ["nullity(K) = 2"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 2 (exact)"}])

# ---------------------------------------------------------------- body
Lb = 4.0
SBD = {"name": "BD", "material": "STEEL", "area": 0.012, "i33": 3e-4, "i22": 1e-4, "j": 2e-4}
EI3, EI2, GJb, EAb = E * SBD["i33"], E * SBD["i22"], G * SBD["j"], E * SBD["area"]


def vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def tip_of_x_cantilever(F, M):
    """Tip of a cantilever along +X under an end force and moment. Local 2 = +Z,
    so Z bending uses I33 and Y bending I22 (Euler-Bernoulli)."""
    u = (F[0] * Lb / EAb,
         F[1] * Lb**3 / (3 * EI2) + M[2] * Lb**2 / (2 * EI2),
         F[2] * Lb**3 / (3 * EI3) - M[1] * Lb**2 / (2 * EI3))
    th = (M[0] * Lb / GJb,
          -F[2] * Lb**2 / (2 * EI3) + M[1] * Lb / EI3,
          F[1] * Lb**2 / (2 * EI2) + M[2] * Lb / EI2)
    return u, th


Fb3 = (5_000.0, -8_000.0, -12_000.0)
rP = (0.7, 1.1, -0.5)   # loaded joint P, from the tip, not on any element
rQ = (-0.4, 0.3, 0.9)   # unloaded joint Q, kinematics only
ub, thb = tip_of_x_cantilever(Fb3, vcross(rP, Fb3))
uP = lin(ub, vcross(thb, rP))
uQ = lin(ub, vcross(thb, rQ))
at_base = lin((Lb, 0.0, 0.0), rP)
Mbase = vcross(at_base, Fb3)
exp_b = [exp("external_work", "LC1", "", "", 0.5 * sum(f * v for f, v in zip(Fb3, uP)), "J")]
for nm, uu in [("T", ub), ("P", uP), ("Q", uQ)]:
    for c_, v_ in zip(["UX", "UY", "UZ"], uu):
        exp_b.append(exp("joint_displacement", "LC1", nm, c_, v_, "m"))
    for c_, v_ in zip(["RX", "RY", "RZ"], thb):
        exp_b.append(exp("joint_displacement", "LC1", nm, c_, v_, "rad"))
for c_, v_ in zip(["FX", "FY", "FZ"], Fb3):
    exp_b.append(exp("joint_reaction", "LC1", "A", c_, -v_, "N"))
for c_, v_ in zip(["MX", "MY", "MZ"], Mbase):
    exp_b.append(exp("joint_reaction", "LC1", "A", c_, -v_, "N*m"))
write("V-BODY-001", "Body constraint: oblique load on a joint rigidly tied to a cantilever tip", ["F04-005", "F08"], model(
    "V-BODY-001 rigid body at a cantilever tip",
    [J("A", 0, 0, 0, FIX), J("T", Lb, 0, 0), J("P", *lin((Lb, 0, 0), rP)), J("Q", *lin((Lb, 0, 0), rQ))],
    [{"name": "F1", "i": "A", "j": "T", "section": "BD"}],
    [SBD], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "P", "values": [*Fb3, 0, 0, 0]}],
    schema=3,
    constraints=[{"kind": "Body", "name": "B1", "joints": ["T", "P", "Q"]}],
), {"kind": "analytical", "source": "Cantilever flexibility under the load moved to the tip, plus rigid-body kinematics",
    "derivation": ["M_tip = r x F", "u_tip, theta from the cantilever formulas in each plane and torsion", "u_joint = u_tip + theta x r",
                   "base reaction = -(F, x_P x F)"]}, exp_b)

# ---------------------------------------------------------------- equal
Le1, Le2, Pe3 = 2.0, 3.0, 30_000.0
ke1, ke2 = 3 * E * I / Le1**3, 3 * E * I / Le2**3
de = Pe3 / (ke1 + ke2)
# Two cantilevers meeting at coincident joints R and S: only UZ is tied, so
# each tip keeps its own rotation and shares the load by stiffness.
exp_e = [exp("joint_displacement", "LC1", "R", "UZ", -de, "m"),
         exp("joint_displacement", "LC1", "S", "UZ", -de, "m"),
         exp("joint_displacement", "LC1", "R", "RY", ke1 * de * Le1**2 / (2 * E * I), "rad"),
         exp("joint_displacement", "LC1", "S", "RY", -ke2 * de * Le2**2 / (2 * E * I), "rad"),
         exp("joint_reaction", "LC1", "A", "FZ", ke1 * de, "N"),
         exp("joint_reaction", "LC1", "A", "MY", -ke1 * de * Le1, "N*m"),
         exp("joint_reaction", "LC1", "B", "FZ", ke2 * de, "N"),
         exp("joint_reaction", "LC1", "B", "MY", ke2 * de * Le2, "N*m"),
         exp("frame_station", "LC1", "F1", "M3", 0.0, "N*m", 1.0),
         exp("frame_station", "LC1", "F2", "M3", 0.0, "N*m", 0.0),
         exp("external_work", "LC1", "", "", Pe3 * de / 2, "J")]
write("V-EQ-001", "Equal constraint: load shared by two cantilevers with tied UZ at coincident joints", ["F04-005"], model(
    "V-EQ-001 equal UZ between two cantilevers",
    [J("A", 0, 0, 0, FIX), J("R", Le1, 0, 0), J("S", Le1, 0, 0), J("B", Le1 + Le2, 0, 0, FIX)],
    [{"name": "F1", "i": "A", "j": "R", "section": "B"}, {"name": "F2", "i": "S", "j": "B", "section": "B"}],
    [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "R", "values": [0, 0, -Pe3, 0, 0, 0]}],
    schema=3,
    constraints=[{"kind": "Equal", "name": "E1", "components": [False, False, True, False, False, False], "joints": ["R", "S"]}],
), {"kind": "analytical", "source": "Two springs in parallel, k = 3 E I / L^3 for each cantilever",
    "derivation": ["delta = P / (k1 + k2)", "V_i = k_i delta, M_base = V_i L_i", "only the shear crosses the joint: zero moment at the tips"]}, exp_e)

# A bar inside a body deforms in no way, so it holds nothing: six free modes.
# Oblique on purpose: its reduced stiffness is pure rounding noise, which must
# not pass as a pivot (decision 0011).
write("V-MECH-008", "Bar with both ends in one body and no supports", ["F04-005", "F08", "stability"], model(
    "V-MECH-008 rigid body without supports",
    [J("1", 0, 0, 0), J("2", 3, 1.7, 0.9)],
    [{"name": "F1", "i": "1", "j": "2", "section": "B"}],
    [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "2", "values": [0, 0, -P, 0, 0, 0]}],
    schema=3,
    constraints=[{"kind": "Body", "name": "B1", "joints": ["1", "2"]}],
), {"kind": "analytical", "source": "A free rigid body has six rigid-body modes", "derivation": ["nullity(K) = 6"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 6 (exact)"}])


# ---------------------------------------------------------------- springs
def JS(name, x, y, z, r=None, springs=None):
    d = J(name, x, y, z, r)
    d["springs"] = springs
    return d


Ls1, Pk, kt1, kr1 = 3.0, 10_000.0, 2.0e6, 5.0e6
kc = 3 * E * I / Ls1**3
d1 = Pk / (kc + kt1)
Rt1 = kt1 * d1
# Rotational spring at the tip: theta from compatibility with M_y = -kr theta.
th2 = (Pk * Ls1**2 / (2 * E * I)) / (1 + kr1 * Ls1 / (E * I))
uz2 = -Pk * Ls1**3 / (3 * E * I) + kr1 * th2 * Ls1**2 / (2 * E * I)
exp_s1 = [exp("joint_displacement", "LC1", "T1", "UZ", -d1, "m"),
          exp("joint_reaction", "LC1", "T1", "FZ", Rt1, "N"),
          exp("joint_reaction", "LC1", "A1", "FZ", Pk - Rt1, "N"),
          exp("joint_reaction", "LC1", "A1", "MY", -(Pk - Rt1) * Ls1, "N*m"),
          exp("joint_displacement", "LC1", "T2", "UZ", uz2, "m"),
          exp("joint_displacement", "LC1", "T2", "RY", th2, "rad"),
          exp("joint_reaction", "LC1", "T2", "MY", -kr1 * th2, "N*m"),
          exp("joint_reaction", "LC1", "A2", "FZ", Pk, "N"),
          exp("joint_reaction", "LC1", "A2", "MY", -Pk * Ls1 + kr1 * th2, "N*m"),
          exp("external_work", "LC1", "", "", 0.5 * Pk * (d1 - uz2), "J")]
write("V-SPR-001", "Joint springs: translational and rotational at a cantilever tip", ["F04-002"], model(
    "V-SPR-001 cantilevers on tip springs",
    [J("A1", 0, 0, 0, FIX), JS("T1", Ls1, 0, 0, None, [0, 0, kt1, 0, 0, 0]),
     J("A2", 0, 4, 0, FIX), JS("T2", Ls1, 4, 0, None, [0, 0, 0, 0, kr1, 0])],
    [{"name": "F1", "i": "A1", "j": "T1", "section": "B"}, {"name": "F2", "i": "A2", "j": "T2", "section": "B"}],
    [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "T1", "values": [0, 0, -Pk, 0, 0, 0]},
                 {"pattern": "L", "joint": "T2", "values": [0, 0, -Pk, 0, 0, 0]}],
    schema=3,
), {"kind": "analytical", "source": "Springs in parallel; cantilever under tip force and restoring moment",
    "derivation": ["delta = P / (3 E I / L^3 + k)", "theta = (P L^2 / (2 E I)) / (1 + kr L / (E I))", "u = -P L^3/(3 E I) + kr theta L^2/(2 E I)"]}, exp_s1)

# Floor with no frames at all: only springs and the diaphragm hold it.
pts_s = [(0.0, 0.0, 3.0e6, 1.0e6), (6.0, 0.0, 1.0e6, 2.0e6), (6.0, 4.0, 2.0e6, 4.0e6)]
Fa_s, Mn_s = 25_000.0, 40_000.0
uas, ubs, ths = rigid_floor([(a_, b_, ka, kb, 0.0) for a_, b_, ka, kb in pts_s],
                            [(0.0, 0.0, Fa_s, 0.0, 0.0), (6.0, 4.0, 0.0, 0.0, Mn_s)])
HELD = [False, False, True, True, True, False]
exp_s2 = []
for k_, (a_, b_, ka, kb) in enumerate(pts_s):
    ua_, ub_ = uas - ths * b_, ubs + ths * a_
    exp_s2 += [exp("joint_displacement", "LC1", f"N{k_}", "UX", ua_, "m"),
               exp("joint_displacement", "LC1", f"N{k_}", "UY", ub_, "m"),
               exp("joint_displacement", "LC1", f"N{k_}", "RZ", ths, "rad"),
               exp("joint_reaction", "LC1", f"N{k_}", "FX", -ka * ua_, "N"),
               exp("joint_reaction", "LC1", f"N{k_}", "FY", -kb * ub_, "N")]
write("V-SPR-002", "Rigid floor held only by springs on tied joints", ["F04-002", "F04-005"], model(
    "V-SPR-002 floor on springs",
    [JS(f"N{k_}", a_, b_, 0, HELD, [ka, kb, 0, 0, 0, 0]) for k_, (a_, b_, ka, kb) in enumerate(pts_s)],
    [], [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "N0", "values": [Fa_s, 0, 0, 0, 0, 0]},
                 {"pattern": "L", "joint": "N2", "values": [0, 0, 0, 0, 0, Mn_s]}],
    schema=3,
    constraints=[{"kind": "Diaphragm", "name": "D1", "joints": ["N0", "N1", "N2"]}],
), {"kind": "analytical", "source": "Three-DOF rigid floor on springs, same closed form as V-DIA-001 with no columns",
    "derivation": ["K q = F from the energy of the springs", "spring reaction = -k u"]}, exp_s2)

# ---------------------------------------------------------------- imposed
Lm, dm, qm = 5.0, 0.012, 8_000.0
Vm = 12 * E * I * dm / Lm**3
Mm = 6 * E * I * dm / Lm**2
Mq = qm * Lm**2 / 12
Rq = qm * Lm / 2
# Case SET: end B of a clamped beam moves down by dm. Case Q: uniform load.
# Case BOTH must be their sum, solved as one case. Combination 2 SET + Q.
exp_m = []
for case_, s_, q_ in [("SET", 1.0, 0.0), ("Q", 0.0, 1.0), ("BOTH", 1.0, 1.0), ("CMB", 2.0, 1.0)]:
    exp_m += [exp("joint_displacement", case_, "B", "UZ", -s_ * dm, "m"),
              exp("joint_reaction", case_, "A", "FZ", s_ * Vm + q_ * Rq, "N"),
              exp("joint_reaction", case_, "B", "FZ", -s_ * Vm + q_ * Rq, "N"),
              exp("joint_reaction", case_, "A", "MY", -s_ * Mm - q_ * Mq, "N*m"),
              exp("joint_reaction", case_, "B", "MY", -s_ * Mm + q_ * Mq, "N*m"),
              exp("frame_station", case_, "F1", "M3", -s_ * Mm - q_ * Mq, "N*m", 0.0),
              exp("frame_station", case_, "F1", "M3", q_ * qm * Lm**2 / 24, "N*m", 0.5),
              exp("frame_station", case_, "F1", "M3", s_ * Mm - q_ * Mq, "N*m", 1.0)]
exp_m.append(exp("external_work", "SET", "", "", 0.5 * Vm * dm, "J"))
write("V-SET-001", "Support settlement on a clamped beam, alone, with span load and in a combination", ["F04-006", "F06-003", "F16"], model(
    "V-SET-001 clamped beam, settlement",
    [J("A", 0, 0, 0, FIX), J("B", Lm, 0, 0, FIX)],
    [{"name": "F1", "i": "A", "j": "B", "section": "B"}],
    [SEC], [{"name": "S"}, {"name": "UDL"}],
    frame_loads=[{"pattern": "UDL", "frame": "F1", "load": {"kind": "Uniform", "direction": "Gravity", "value": qm}}],
    cases=[{"type": "LinearStatic", "name": "SET", "loads": [{"pattern": "S", "scale": 1.0}]},
           {"type": "LinearStatic", "name": "Q", "loads": [{"pattern": "UDL", "scale": 1.0}]},
           {"type": "LinearStatic", "name": "BOTH", "loads": [{"pattern": "S", "scale": 1.0}, {"pattern": "UDL", "scale": 1.0}]}],
    combos=[{"type": "LinearAdd", "name": "CMB", "cases": [{"case": "SET", "scale": 2.0}, {"case": "Q", "scale": 1.0}]}],
    schema=3,
    imposed=[{"pattern": "S", "joint": "B", "values": [0, 0, -dm, 0, 0, 0]}],
), {"kind": "analytical", "source": "Clamped beam under relative end displacement; superposition with the fixed-end uniform load",
    "derivation": ["V = 12 E I d / L^3, M = 6 E I d / L^2, antisymmetric", "q: R = q L/2, M_end = q L^2/12, M_mid = q L^2/24", "W = V d / 2"]}, exp_m)

# Imposed rotation; shear-deformable end movement; middle support of a
# two-span beam; moving grounded end of a spring. Independent load cases.
tm = 0.003
SHD = dict(SR, name="SH")
PHI = 12 * E * SHD["i33"] / (G * SHD["as2"] * Lm**2)
Vt = 12 * E * SHD["i33"] * dm / (Lm**3 * (1 + PHI))
Lt = 4.0
Rmid = 6 * E * I * dm / Lt**3
ks, ug = 1.5e6, -0.02
kcs = 3 * E * I / Ls1**3
us = ks * ug / (ks + kcs)
Rs = ks * (ug - us)
names_i = ["ROT", "TIM", "SPAN", "GND"]
write("V-SET-002", "Imposed rotation, shear deformation, middle support, grounded spring end", ["F04-006", "F04-002", "F02-003"], model(
    "V-SET-002 imposed displacements",
    [J("A", 0, 0, 0, FIX), J("B", Lm, 0, 0, FIX),
     J("C", 0, 4, 0, FIX), J("D", Lm, 4, 0, FIX),
     J("E", 0, 8, 0, PIN), J("M", Lt, 8, 0, [False, False, True, False, False, False]), J("F", 2 * Lt, 8, 0, ROL),
     J("G", 0, 12, 0, FIX), JS("H", Ls1, 12, 0, None, [0, 0, ks, 0, 0, 0])],
    [{"name": "F1", "i": "A", "j": "B", "section": "B"}, {"name": "F2", "i": "C", "j": "D", "section": "SH"},
     {"name": "F3", "i": "E", "j": "M", "section": "B"}, {"name": "F4", "i": "M", "j": "F", "section": "B"},
     {"name": "F5", "i": "G", "j": "H", "section": "B"}],
    [SEC, SHD], [{"name": n} for n in names_i],
    cases=[{"type": "LinearStatic", "name": n, "loads": [{"pattern": n, "scale": 1.0}]} for n in names_i],
    schema=3,
    imposed=[{"pattern": "ROT", "joint": "A", "values": [0, 0, 0, 0, tm, 0]},
             {"pattern": "TIM", "joint": "D", "values": [0, 0, -dm, 0, 0, 0]},
             {"pattern": "SPAN", "joint": "M", "values": [0, 0, -dm, 0, 0, 0]},
             {"pattern": "GND", "joint": "H", "values": [0, 0, ug, 0, 0, 0]}],
), {"kind": "analytical", "source": "Slope-deflection of a clamped beam, Timoshenko shear factor, simple beam of span 2L under a central force, springs in series",
    "derivation": ["M_A = 4 E I t/L, M_B = 2 E I t/L, V = 6 E I t/L^2", "V = 12 E I d/(L^3 (1 + Phi)), Phi = 12 E I/(G As L^2)",
                   "R_mid = 6 E I d/L^3 for spans L, end rotation = R_mid L^2/(4 E I)",
                   "u = k u_g/(k + 3 E I/L^3), spring force = k (u_g - u)"]}, [
    exp("joint_reaction", "ROT", "A", "MY", 4 * E * I * tm / Lm, "N*m"),
    exp("joint_reaction", "ROT", "B", "MY", 2 * E * I * tm / Lm, "N*m"),
    exp("joint_reaction", "ROT", "A", "FZ", -6 * E * I * tm / Lm**2, "N"),
    exp("joint_reaction", "ROT", "B", "FZ", 6 * E * I * tm / Lm**2, "N"),
    exp("joint_displacement", "ROT", "A", "RY", tm, "rad"),
    exp("external_work", "ROT", "", "", 2 * E * I * tm**2 / Lm, "J"),
    exp("joint_reaction", "TIM", "C", "FZ", Vt, "N"),
    exp("joint_reaction", "TIM", "D", "FZ", -Vt, "N"),
    exp("joint_reaction", "TIM", "C", "MY", -Vt * Lm / 2, "N*m"),
    exp("external_work", "TIM", "", "", 0.5 * Vt * dm, "J"),
    exp("joint_reaction", "SPAN", "M", "FZ", -Rmid, "N"),
    exp("joint_reaction", "SPAN", "E", "FZ", Rmid / 2, "N"),
    exp("joint_reaction", "SPAN", "F", "FZ", Rmid / 2, "N"),
    exp("joint_displacement", "SPAN", "E", "RY", Rmid * Lt**2 / (4 * E * I), "rad"),
    exp("joint_displacement", "SPAN", "F", "RY", -Rmid * Lt**2 / (4 * E * I), "rad"),
    exp("joint_displacement", "SPAN", "M", "RY", 0.0, "rad"),
    exp("frame_station", "SPAN", "F3", "M3", Rmid * Lt / 2, "N*m", 1.0),
    exp("external_work", "SPAN", "", "", 0.5 * Rmid * dm, "J"),
    exp("joint_displacement", "GND", "H", "UZ", us, "m"),
    exp("joint_reaction", "GND", "H", "FZ", Rs, "N"),
    exp("joint_reaction", "GND", "G", "FZ", -Rs, "N"),
    exp("joint_reaction", "GND", "G", "MY", Rs * Ls1, "N*m"),
    exp("external_work", "GND", "", "", 0.5 * Rs * ug, "J"),
])

# ---------------------------------------------------------------- span loads
Lt3, qt3 = 6.0, 9_000.0


def trap(frame, q_start, q_end, a=0.0, b=1.0, direction="Gravity"):
    return {"pattern": "L", "frame": frame, "load": {"kind": "Trapezoidal", "direction": direction, "rel_start": a,
                                                     "rel_end": b, "value_start": q_start, "value_end": q_end}}


# Simply supported, 0 at A to q at B: in two elements, so the mid deflection is a
# joint; in one element; and clamped at both ends.
write("V-TRAP-001", "Triangular load: simply supported and clamped beams", ["F06-006", "F08", "F18"], model(
    "V-TRAP-001 triangular load",
    [J("A", 0, 0, 0, PIN), J("M", Lt3 / 2, 0, 0), J("B", Lt3, 0, 0, ROL),
     J("C", 0, 3, 0, PIN), J("D", Lt3, 3, 0, ROL),
     J("E", 0, 6, 0, FIX), J("F", Lt3, 6, 0, FIX)],
    [{"name": "F1", "i": "A", "j": "M", "section": "B"}, {"name": "F2", "i": "M", "j": "B", "section": "B"},
     {"name": "F3", "i": "C", "j": "D", "section": "B"}, {"name": "F4", "i": "E", "j": "F", "section": "B"}],
    [SEC], [{"name": "L"}],
    frame_loads=[trap("F1", 0.0, qt3 / 2), trap("F2", qt3 / 2, qt3), trap("F3", 0.0, qt3), trap("F4", 0.0, qt3)],
    schema=4,
), {"kind": "analytical", "source": "Classic results for a triangular load on a beam",
    "derivation": ["simply supported: R_A = q L/6, R_B = q L/3, M(x) = q L x/6 - q x^3/(6 L)",
                   "delta_mid = 5 q L^4/(768 E I), theta_A = 7 q L^3/(360 E I), theta_B = q L^3/(45 E I)",
                   "clamped: R_E = 3 q L/20, R_F = 7 q L/20, M_E = q L^2/30, M_F = q L^2/20"]}, [
    exp("joint_displacement", "LC1", "M", "UZ", -5 * qt3 * Lt3**4 / (768 * E * I), "m"),
    exp("joint_displacement", "LC1", "A", "RY", 7 * qt3 * Lt3**3 / (360 * E * I), "rad"),
    exp("joint_displacement", "LC1", "B", "RY", -qt3 * Lt3**3 / (45 * E * I), "rad"),
    exp("joint_reaction", "LC1", "A", "FZ", qt3 * Lt3 / 6, "N"),
    exp("joint_reaction", "LC1", "B", "FZ", qt3 * Lt3 / 3, "N"),
    exp("joint_reaction", "LC1", "C", "FZ", qt3 * Lt3 / 6, "N"),
    exp("joint_reaction", "LC1", "D", "FZ", qt3 * Lt3 / 3, "N"),
    exp("frame_station", "LC1", "F3", "M3", qt3 * Lt3 * (Lt3 / 2) / 6 - qt3 * (Lt3 / 2)**3 / (6 * Lt3), "N*m", 0.5),
    exp("frame_station", "LC1", "F3", "M3", qt3 * Lt3 * (Lt3 / 4) / 6 - qt3 * (Lt3 / 4)**3 / (6 * Lt3), "N*m", 0.25),
    exp("joint_reaction", "LC1", "E", "FZ", 3 * qt3 * Lt3 / 20, "N"),
    exp("joint_reaction", "LC1", "F", "FZ", 7 * qt3 * Lt3 / 20, "N"),
    exp("joint_reaction", "LC1", "E", "MY", -qt3 * Lt3**2 / 30, "N*m"),
    exp("joint_reaction", "LC1", "F", "MY", qt3 * Lt3**2 / 20, "N*m"),
    exp("frame_station", "LC1", "F4", "M3", -qt3 * Lt3**2 / 30, "N*m", 0.0),
    exp("frame_station", "LC1", "F4", "M3", -qt3 * Lt3**2 / 20, "N*m", 1.0),
])


def simpson(fn, lo, hi, n=2000):
    h = (hi - lo) / n
    return h / 3 * (fn(lo) + fn(hi) + sum((4 if k % 2 else 2) * fn(lo + k * h) for k in range(1, n)))


def partial_cantilever(q_of, lo, hi, L_, EI_, GAs_):
    """Tip of a cantilever by summing tip load results along the loaded zone:
    a load P at s gives P s^2 (3 L - s)/(6 E I) + P s/(G As) and P s^2/(2 E I)."""
    shear = (lambda s: q_of(s) * s / GAs_) if GAs_ else (lambda s: 0.0)
    return (simpson(lambda s: q_of(s) * s**2 * (3 * L_ - s) / (6 * EI_) + shear(s), lo, hi),
            simpson(lambda s: q_of(s) * s**2 / (2 * EI_), lo, hi),
            simpson(q_of, lo, hi),
            simpson(lambda s: q_of(s) * s, lo, hi))


# Partial loads on cantilevers: constant, linear, in a shear-deformable bar, and
# a gravity load on an inclined bar. a, b are absolute distances.
Lp2, ap2, bp2 = 5.0, 1.0, 4.0
q1p, q2p = 6_000.0, 14_000.0
linear_q = lambda s: q1p + (q2p - q1p) * (s - ap2) / (bp2 - ap2)
exp_p, exp_ps = [], []
for fr_, jt, base, q_fn, s_, GA_, v1, v2 in [
    ("PC", "C1", "C0", lambda s: q1p, SEC, None, q1p, q1p),
    ("PL", "L1", "L0", linear_q, SEC, None, q1p, q2p),
    ("PS", "S1", "S0", linear_q, SR, G * SR["as2"], q1p, q2p),
]:
    dtip, ttip, Ftot, Mtot = partial_cantilever(q_fn, ap2, bp2, Lp2, E * s_["i33"], GA_)
    # Section at x, inside the loaded zone: only the load beyond x counts.
    x_mid = Lp2 / 2
    M_mid = simpson(lambda s: q_fn(s) * (s - x_mid), x_mid, bp2)
    (exp_ps if fr_ == "PS" else exp_p).extend([
        exp("joint_displacement", "LC1", jt, "UZ", -dtip, "m"),
        exp("joint_displacement", "LC1", jt, "RY", ttip, "rad"),
        exp("joint_reaction", "LC1", base, "FZ", Ftot, "N"),
        exp("joint_reaction", "LC1", base, "MY", -Mtot, "N*m"),
        exp("frame_station", "LC1", fr_, "M3", -Mtot, "N*m", 0.0),
        exp("frame_station", "LC1", fr_, "M3", -M_mid, "N*m", 0.5),
        exp("frame_station", "LC1", fr_, "V2", -simpson(q_fn, x_mid, bp2), "N", 0.5),
        exp("frame_station", "LC1", fr_, "M3", 0.0, "N*m", 1.0)])
# Inclined 45 deg in XZ: triangular gravity load along the bar, 0 at the base.
ci = math.sqrt(0.5)
Li, qi = 4.0, 5_000.0
Fi = qi * Li / 2
exp_p += [exp("joint_reaction", "LC1", "I0", "FZ", Fi, "N"),
          exp("joint_reaction", "LC1", "I0", "FX", 0.0, "N"),
          exp("joint_reaction", "LC1", "I0", "MY", -Fi * (2 * Li / 3) * ci, "N*m")]
ref_partial = {"kind": "analytical", "source": "Integral of the cantilever tip-load results over the loaded zone, by Simpson in tools/gen_cases.py",
               "derivation": ["load P at s: tip deflection P s^2 (3 L - s)/(6 E I) + P s/(G As), rotation P s^2/(2 E I)",
                              "section actions from the load beyond the section", "inclined bar: F = q L/2 at 2 L/3 along the bar"]}
write("V-TRAP-002", "Partial span loads: constant, linear, inclined bar under gravity", ["F06-006", "F18"], model(
    "V-TRAP-002 partial span loads",
    [J("C0", 0, 0, 0, FIX), J("C1", Lp2, 0, 0), J("L0", 0, 3, 0, FIX), J("L1", Lp2, 3, 0),
     J("I0", 0, 9, 0, FIX), J("I1", Li * ci, 9, Li * ci)],
    [{"name": "PC", "i": "C0", "j": "C1", "section": "B"}, {"name": "PL", "i": "L0", "j": "L1", "section": "B"},
     {"name": "PI", "i": "I0", "j": "I1", "section": "B"}],
    [SEC], [{"name": "L"}],
    frame_loads=[trap("PC", q1p, q1p, ap2 / Lp2, bp2 / Lp2), trap("PL", q1p, q2p, ap2 / Lp2, bp2 / Lp2), trap("PI", 0.0, qi)],
    schema=4,
), ref_partial, exp_p)
# Apart, as in V-OFF-003: Pynite has no shear deformation, and this bar alone
# would leave the model above with no external comparison.
write("V-TRAP-003", "Partial linear span load with shear deformation", ["F06-006", "F02-003", "F18"], model(
    "V-TRAP-003 partial load on a shear-deformable bar",
    [J("S0", 0, 0, 0, FIX), J("S1", Lp2, 0, 0)],
    [{"name": "PS", "i": "S0", "j": "S1", "section": "R"}],
    [SR], [{"name": "L"}],
    frame_loads=[trap("PS", q1p, q2p, ap2 / Lp2, bp2 / Lp2)],
    schema=4,
), ref_partial, exp_ps)

# Span moments on cantilevers along +X (local 1 = +X, 2 = +Z, 3 = -Y).
Lm3, am3, M0 = 5.0, 2.0, 30_000.0
SM = {"name": "M", "material": "STEEL", "area": 0.01, "i33": 2e-4, "i22": 1e-4, "j": 3e-4}
EIm3, EIm2, GJm = E * SM["i33"], E * SM["i22"], G * SM["j"]
m0, t0 = 8_000.0, 6_000.0


def moment_load(frame, direction, value, rel):
    return {"pattern": "L", "frame": frame, "load": {"kind": "PointMoment", "direction": direction, "rel": rel, "value": value}}


def moment_trap(frame, direction, v1, v2):
    return {"pattern": "L", "frame": frame, "load": {"kind": "TrapezoidalMoment", "direction": direction, "rel_start": 0.0,
                                                     "rel_end": 1.0, "value_start": v1, "value_end": v2}}


rel3 = am3 / Lm3
thM3 = M0 * am3 / EIm3
thM2 = M0 * am3 / EIm2


def moment_model(title, names, loads):
    return model(
        title,
        [j_ for k_, n_ in enumerate(names) for j_ in (J(n_ + "0", 0, 3.0 * k_, 0, FIX), J(n_ + "1", Lm3, 3.0 * k_, 0))],
        [{"name": "F" + n_, "i": n_ + "0", "j": n_ + "1", "section": "M"} for n_ in names],
        [SM], [{"name": "L"}], frame_loads=loads, schema=4)


write("V-MOM-001", "Concentrated span moments about each local axis", ["F06-007", "F18"], moment_model(
    "V-MOM-001 concentrated span moments", ["A", "B", "C"],
    [moment_load("FA", "GlobalY", M0, rel3), moment_load("FB", "GlobalZ", M0, rel3), moment_load("FC", "Local1", M0, rel3)],
), {"kind": "analytical", "source": "Cantilever under a moment: only the part from the support to the moment bends",
    "derivation": ["theta = M a/(E I), tip deflection = M a^2/(2 E I) + M a (L - a)/(E I)", "torque: rotation T a/(G J)"]}, [
    exp("joint_displacement", "LC1", "A1", "RY", thM3, "rad"),
    exp("joint_displacement", "LC1", "A1", "UZ", -(M0 * am3**2 / (2 * EIm3) + thM3 * (Lm3 - am3)), "m"),
    exp("joint_reaction", "LC1", "A0", "MY", -M0, "N*m"),
    exp("frame_station", "LC1", "FA", "M3", -M0, "N*m", 0.25),
    exp("frame_station", "LC1", "FA", "M3", 0.0, "N*m", 0.5),
    exp("joint_displacement", "LC1", "B1", "RZ", thM2, "rad"),
    exp("joint_displacement", "LC1", "B1", "UY", M0 * am3**2 / (2 * EIm2) + thM2 * (Lm3 - am3), "m"),
    exp("joint_reaction", "LC1", "B0", "MZ", -M0, "N*m"),
    exp("frame_station", "LC1", "FB", "M2", M0, "N*m", 0.25),
    exp("frame_station", "LC1", "FB", "M2", 0.0, "N*m", 0.5),
    exp("joint_displacement", "LC1", "C1", "RX", M0 * am3 / GJm, "rad"),
    exp("joint_reaction", "LC1", "C0", "MX", -M0, "N*m"),
    exp("frame_station", "LC1", "FC", "T", M0, "N*m", 0.25),
    exp("frame_station", "LC1", "FC", "T", 0.0, "N*m", 0.5),
])
write("V-MOM-002", "Distributed span moments: uniform bending and linear torque", ["F06-007", "F18"], moment_model(
    "V-MOM-002 distributed span moments", ["D", "E"],
    [moment_trap("FD", "GlobalY", m0, m0), moment_trap("FE", "Local1", 0.0, t0)],
), {"kind": "analytical", "source": "Cantilever under distributed moments, by integrating the section actions",
    "derivation": ["uniform moment m: theta = m L^2/(2 E I), deflection = m L^3/(3 E I)",
                   "torque 0 to t: T(x) = t (L^2 - x^2)/(2 L), rotation t L^2/(3 G J)"]}, [
    exp("joint_displacement", "LC1", "D1", "RY", m0 * Lm3**2 / (2 * EIm3), "rad"),
    exp("joint_displacement", "LC1", "D1", "UZ", -m0 * Lm3**3 / (3 * EIm3), "m"),
    exp("joint_reaction", "LC1", "D0", "MY", -m0 * Lm3, "N*m"),
    exp("frame_station", "LC1", "FD", "M3", -m0 * Lm3 / 2, "N*m", 0.5),
    exp("joint_displacement", "LC1", "E1", "RX", t0 * Lm3**2 / (3 * GJm), "rad"),
    exp("joint_reaction", "LC1", "E0", "MX", -t0 * Lm3 / 2, "N*m"),
    exp("frame_station", "LC1", "FE", "T", 3 * t0 * Lm3 / 8, "N*m", 0.5),
])

# ---------------------------------------------------------------- subdivision
Lz, qz = 5.0, 8_000.0


def udl(frame, q=qz):
    return {"pattern": "L", "frame": frame, "load": {"kind": "Uniform", "direction": "Gravity", "value": q}}


def ss_defl(q, L_, x):
    return q * x * (L_**3 - 2 * L_ * x**2 + x**3) / (24 * E * I)


# FA runs through joint M, a support: two-span continuous beam from one frame.
# FB in 4 pieces: generated joints report the deflection inside the frame.
# FC: 3 pieces, with offsets and end releases only at the outer ends.
# FD: 5 pieces, a concentrated force exactly on a cut and a moment inside a piece.
ac3, Lc3, qc3 = 0.4, 6.0, 7_000.0
Ld3, Mz3, Pz3 = 5.0, 12_000.0, 9_000.0
sP = 0.6 * Ld3
aM = 0.5 * Ld3
thD = Pz3 * sP**2 / (2 * E * I) + Mz3 * aM / (E * I)
uD = Pz3 * sP**2 * (3 * Ld3 - sP) / (6 * E * I) + Mz3 * aM**2 / (2 * E * I) + Mz3 * aM * (Ld3 - aM) / (E * I)
RMb = Pz3 * sP + Mz3
write("V-MESH-001", "Frames subdivided: through a support, evenly, with offsets and releases, loads on cuts", ["F01-006", "F06-003", "F06-006", "F06-007"], model(
    "V-MESH-001 automatic subdivision",
    [J("A", 0, 0, 0, PIN), J("M", Lz, 0, 0, [False, False, True, False, False, False]), J("B", 2 * Lz, 0, 0, ROL),
     J("C", 0, 3, 0, PIN), J("D", Lz, 3, 0, ROL),
     J("E", 0, 6, 0, FIX), J("F", Lc3 + 2 * ac3, 6, 0, FIX),
     J("G", 0, 9, 0, FIX), J("H", Ld3, 9, 0)],
    [{"name": "FA", "i": "A", "j": "B", "section": "B", "auto_mesh": {"at_joints": True}},
     {"name": "FB", "i": "C", "j": "D", "section": "B", "auto_mesh": {"segments": 4}},
     {"name": "FC", "i": "E", "j": "F", "section": "B", "auto_mesh": {"segments": 3},
      "offsets": {"i": [ac3, 0, 0], "j": [-ac3, 0, 0]},
      "releases": {"i": [False, False, False, False, False, True], "j": [False, False, False, False, False, True]}},
     {"name": "FD", "i": "G", "j": "H", "section": "B", "auto_mesh": {"segments": 5}}],
    [SEC], [{"name": "L"}],
    frame_loads=[udl("FA"), udl("FB"), trap("FC", 0.0, qc3),
                 {"pattern": "L", "frame": "FD", "load": {"kind": "Point", "direction": "Gravity", "rel": 0.6, "value": Pz3}},
                 moment_load("FD", "GlobalY", Mz3, 0.5)],
    schema=5,
), {"kind": "analytical", "source": "Classic results: two-span beam, simply supported beam, triangular load, cantilever",
    "derivation": ["two spans L: R_A = 3 q L/8, R_M = 5 q L/4, M_M = -q L^2/8", "delta(x) = q x (L^3 - 2 L x^2 + x^3)/(24 E I)",
                   "released ends with arms a: M_support = R a", "cantilever: superposition of a force at s and a moment at a"]}, [
    exp("joint_reaction", "LC1", "A", "FZ", 3 * qz * Lz / 8, "N"),
    exp("joint_reaction", "LC1", "M", "FZ", 5 * qz * Lz / 4, "N"),
    exp("joint_reaction", "LC1", "B", "FZ", 3 * qz * Lz / 8, "N"),
    exp("frame_station", "LC1", "FA", "M3", -qz * Lz**2 / 8, "N*m", 0.5),
    exp("frame_station", "LC1", "FA", "M3", qz * Lz**2 / 16, "N*m", 0.25),
    exp("joint_displacement", "LC1", "FB~1", "UZ", -ss_defl(qz, Lz, Lz / 4), "m"),
    exp("joint_displacement", "LC1", "FB~2", "UZ", -ss_defl(qz, Lz, Lz / 2), "m"),
    exp("joint_displacement", "LC1", "FB~3", "UZ", -ss_defl(qz, Lz, 3 * Lz / 4), "m"),
    exp("frame_station", "LC1", "FB", "M3", qz * Lz**2 / 8, "N*m", 0.5),
    exp("frame_station", "LC1", "FB", "V2", qz * Lz / 2 * -1, "N", 0.0),
    exp("joint_reaction", "LC1", "E", "FZ", qc3 * Lc3 / 6, "N"),
    exp("joint_reaction", "LC1", "E", "MY", -qc3 * Lc3 / 6 * ac3, "N*m"),
    exp("joint_reaction", "LC1", "F", "MY", qc3 * Lc3 / 3 * ac3, "N*m"),
    exp("frame_station", "LC1", "FC", "M3", qc3 * Lc3 * (Lc3 / 2) / 6 - qc3 * (Lc3 / 2)**3 / (6 * Lc3), "N*m", 0.5),
    exp("frame_station", "LC1", "FC", "M3", 0.0, "N*m", 0.0),
    exp("frame_station", "LC1", "FC", "M3", 0.0, "N*m", 1.0),
    exp("joint_displacement", "LC1", "H", "UZ", -uD, "m"),
    exp("joint_displacement", "LC1", "H", "RY", thD, "rad"),
    exp("joint_reaction", "LC1", "G", "FZ", Pz3, "N"),
    exp("joint_reaction", "LC1", "G", "MY", -RMb, "N*m"),
    exp("frame_station", "LC1", "FD", "M3", 0.0, "N*m", 1.0),
])

# Two bars crossing at C: one runs through C and is cut there; the other arrives
# at C, pinned so it only gives a transverse spring. Two springs in parallel.
Lg, Pg = 6.0, 30_000.0
k1g, k2g = 48 * E * I / Lg**3, 3 * E * I / (Lg / 2)**3
dg = Pg / (k1g + k2g)
write("V-MESH-002", "Crossing bars connected by subdivision at a joint", ["F01-006", "F04-003"], model(
    "V-MESH-002 crossing bars",
    [J("P", 0, 0, 0, PIN), J("Q", Lg, 0, 0, ROL), J("C", Lg / 2, 0, 0), J("R", Lg / 2, Lg / 2, 0, FIX)],
    [{"name": "F1", "i": "P", "j": "Q", "section": "B", "auto_mesh": {"at_joints": True}},
     {"name": "F2", "i": "R", "j": "C", "section": "B", "releases": {"j": [False, False, False, True, True, True]}}],
    [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "C", "values": [0, 0, -Pg, 0, 0, 0]}],
    schema=5,
), {"kind": "analytical", "source": "Simply supported beam with a central load and a cantilever, as springs in parallel",
    "derivation": ["k1 = 48 E I/L^3, k2 = 3 E I/(L/2)^3", "delta = P/(k1 + k2)", "V_R = k2 delta, M_R = V_R L/2"]}, [
    exp("joint_displacement", "LC1", "C", "UZ", -dg, "m"),
    exp("joint_reaction", "LC1", "P", "FZ", k1g * dg / 2, "N"),
    exp("joint_reaction", "LC1", "R", "FZ", k2g * dg, "N"),
    # The bar is pushed down at C, at r = (0, -L/2, 0) from R: r x F = +V L/2 about
    # X, which the support balances.
    exp("joint_reaction", "LC1", "R", "MX", -k2g * dg * Lg / 2, "N*m"),
    exp("frame_station", "LC1", "F1", "M3", k1g * dg * Lg / 4, "N*m", 0.5),
])

# ---------------------------------------------------------------- envelopes


def env(result, case, entity, component, bound, value, governing, unit, rel=None):
    d = exp(result, case, entity, component, value, unit, rel)
    d["bound"], d["governing"] = bound, governing
    return d


# Simply supported beam under down, heavier and upward uniform loads, and a
# combination of them. Linear in the load, so each extreme has a known source.
Le3, qD, qL3, qW = 6.0, 4_000.0, 6_000.0, -5_000.0
qU = 1.2 * qD + 1.6 * qL3
scale_w = 1.1


def per_load(q):
    return {"R": q * Le3 / 2, "M": q * Le3**2 / 8, "d": -5 * q * Le3**4 / (384 * E * I)}


vals = {"DEAD": per_load(qD), "LIVE": per_load(qL3), "ULS": per_load(qU), "WIND": per_load(scale_w * qW)}
write("V-ENV-001", "Envelope of cases and a combination, with the governing term", ["F16-002", "F16-001"], model(
    "V-ENV-001 envelope",
    [J("A", 0, 0, 0, PIN), J("M", Le3 / 2, 0, 0), J("B", Le3, 0, 0, ROL)],
    [{"name": "F1", "i": "A", "j": "M", "section": "B"}, {"name": "F2", "i": "M", "j": "B", "section": "B"}],
    [SEC], [{"name": "D"}, {"name": "L3"}, {"name": "W"}],
    frame_loads=[{"pattern": p_, "frame": f_, "load": {"kind": "Uniform", "direction": "Gravity", "value": v_}}
                 for p_, v_ in [("D", qD), ("L3", qL3), ("W", qW)] for f_ in ["F1", "F2"]],
    cases=[{"type": "LinearStatic", "name": n_, "loads": [{"pattern": p_, "scale": 1.0}]}
           for n_, p_ in [("DEAD", "D"), ("LIVE", "L3"), ("WIND", "W")]],
    combos=[{"type": "LinearAdd", "name": "ULS", "cases": [{"case": "DEAD", "scale": 1.2}, {"case": "LIVE", "scale": 1.6}]},
            {"type": "Envelope", "name": "ENV", "cases": [{"case": "DEAD", "scale": 1.0}, {"case": "ULS", "scale": 1.0},
                                                          {"case": "WIND", "scale": scale_w}]}],
    schema=5,
), {"kind": "analytical", "source": "Simply supported beam under a uniform load, per term of the envelope",
    "derivation": ["R = q L/2, M_mid = q L^2/8, delta_mid = 5 q L^4/(384 E I)", "the largest down load governs the max reaction; the scaled upward load governs the min"]}, [
    env("envelope_joint_reaction", "ENV", "A", "FZ", "max", vals["ULS"]["R"], "ULS", "N"),
    env("envelope_joint_reaction", "ENV", "A", "FZ", "min", vals["WIND"]["R"], "WIND", "N"),
    env("envelope_joint_displacement", "ENV", "M", "UZ", "min", vals["ULS"]["d"], "ULS", "m"),
    env("envelope_joint_displacement", "ENV", "M", "UZ", "max", vals["WIND"]["d"], "WIND", "m"),
    env("envelope_frame_station", "ENV", "F1", "M3", "max", vals["ULS"]["M"], "ULS", "N*m", 1.0),
    env("envelope_frame_station", "ENV", "F1", "M3", "min", vals["WIND"]["M"], "WIND", "N*m", 1.0),
    exp("joint_reaction", "ULS", "A", "FZ", vals["ULS"]["R"], "N"),
])

# ---------------------------------------------------------------- shapes


def rect_parts(parts):
    """(h, b, y, z) rectangles: area and inertias by the parallel-axis theorem.
    A different route from the outer-minus-inner formulas of the engine."""
    area = sum(h * b for h, b, _, _ in parts)
    i33 = sum(b * h**3 / 12 + h * b * y**2 for h, b, y, _ in parts)
    i22 = sum(h * b**3 / 12 + h * b * z**2 for h, b, _, z in parts)
    return area, i33, i22


def disc(d):
    """Area and inertia of a disc by quadrature, y = r sin t."""
    r = d / 2
    w = lambda t: 2 * r * math.cos(t)
    area = simpson(lambda t: w(t) * r * math.cos(t), -math.pi / 2, math.pi / 2)
    inertia = simpson(lambda t: (r * math.sin(t))**2 * w(t) * r * math.cos(t), -math.pi / 2, math.pi / 2)
    return area, inertia


def rect_torsion(a, b):
    """Saint-Venant series, a >= b."""
    s_ = sum(math.tanh((2 * k + 1) * math.pi * a / (2 * b)) / (2 * k + 1)**5 for k in range(100))
    return a * b**3 / 3 * (1 - 192 / math.pi**5 * (b / a) * s_)


h_, b_, tf_, tw_ = 0.5, 0.2, 0.02, 0.012
hw_ = h_ - 2 * tf_
d_ = (h_ - tf_) / 2
w_ = (b_ - tw_) / 2
ai, i33i, i22i = rect_parts([(tf_, b_, d_, 0.0), (tf_, b_, -d_, 0.0), (hw_, tw_, 0.0, 0.0)])
ab, i33b, i22b = rect_parts([(tf_, b_, d_, 0.0), (tf_, b_, -d_, 0.0), (hw_, tw_, 0.0, w_), (hw_, tw_, 0.0, -w_)])
ar, i33r, i22r = rect_parts([(h_, b_, 0.0, 0.0)])
Dc, Dp, tp = 0.4, 0.5, 0.01
ac, ic = disc(Dc)
ao_, io_ = disc(Dp)
ah_, ih_ = disc(Dp - 2 * tp)
ap, ip = ao_ - ah_, io_ - ih_
hm_, bm_ = h_ - tf_, b_ - tw_
props_s = {
    "RECT": ({"kind": "Rectangle", "depth": h_, "width": b_}, ar, i33r, i22r, rect_torsion(h_, b_), 5 / 6 * ar, 5 / 6 * ar),
    "CIRC": ({"kind": "Circle", "diameter": Dc}, ac, ic, ic, 2 * ic, 0.9 * ac, 0.9 * ac),
    "PIPE": ({"kind": "Pipe", "diameter": Dp, "wall": tp}, ap, ip, ip, 2 * ip, 0.5 * ap, 0.5 * ap),
    "BOX": ({"kind": "Box", "depth": h_, "width": b_, "flange_t": tf_, "web_t": tw_}, ab, i33b, i22b,
            2 * tf_ * tw_ * bm_**2 * hm_**2 / (bm_ * tw_ + hm_ * tf_), 2 * h_ * tw_, 2 * b_ * tf_),
    "ISEC": ({"kind": "ISection", "depth": h_, "width": b_, "flange_t": tf_, "web_t": tw_}, ai, i33i, i22i,
             (2 * b_ * tf_**3 + (h_ - tf_) * tw_**3) / 3, h_ * tw_, 5 / 3 * b_ * tf_),
}
Ls3, Pl3 = 4.0, 25_000.0
jj_s, ff_s, jl_s, secs_s, exp_s = [], [], [], [], []
for k_, (nm, (shape, A_, I3_, I2_, J_, As2_, As3_)) in enumerate(props_s.items()):
    y0 = 3.0 * k_
    secs_s.append({"name": nm, "material": "STEEL", "shape": shape})
    jj_s += [J(nm + "0", 0, y0, 0, FIX), J(nm + "1", Ls3, y0, 0)]
    ff_s.append({"name": "F" + nm, "i": nm + "0", "j": nm + "1", "section": nm})
    for p_, vals_ in [("AX", [Pl3, 0, 0, 0, 0, 0]), ("Z", [0, 0, -Pl3, 0, 0, 0]), ("Y", [0, Pl3, 0, 0, 0, 0]), ("T", [0, 0, 0, Pl3, 0, 0])]:
        jl_s.append({"pattern": p_, "joint": nm + "1", "values": vals_})
    exp_s += [exp("joint_displacement", "AX", nm + "1", "UX", Pl3 * Ls3 / (E * A_), "m"),
              exp("joint_displacement", "Z", nm + "1", "UZ", -(Pl3 * Ls3**3 / (3 * E * I3_) + Pl3 * Ls3 / (G * As2_)), "m"),
              exp("joint_displacement", "Z", nm + "1", "RY", Pl3 * Ls3**2 / (2 * E * I3_), "rad"),
              exp("joint_displacement", "Y", nm + "1", "UY", Pl3 * Ls3**3 / (3 * E * I2_) + Pl3 * Ls3 / (G * As3_), "m"),
              exp("joint_displacement", "T", nm + "1", "RX", Pl3 * Ls3 / (G * J_), "rad")]
# Section without its shear: the deflection is Euler-Bernoulli.
secs_s.append({"name": "RECTEB", "material": "STEEL", "shape": props_s["RECT"][0], "neglect_shear": True})
jj_s += [J("EB0", 0, 30, 0, FIX), J("EB1", Ls3, 30, 0)]
ff_s.append({"name": "FEB", "i": "EB0", "j": "EB1", "section": "RECTEB"})
jl_s.append({"pattern": "Z", "joint": "EB1", "values": [0, 0, -Pl3, 0, 0, 0]})
exp_s.append(exp("joint_displacement", "Z", "EB1", "UZ", -Pl3 * Ls3**3 / (3 * E * i33r), "m"))
write("V-SEC-001", "Parametric sections: axial, both bending planes with shear, and torsion", ["F02-002", "F02-003"], model(
    "V-SEC-001 parametric sections",
    jj_s, ff_s, secs_s, [{"name": n_} for n_ in ["AX", "Z", "Y", "T"]],
    joint_loads=jl_s,
    cases=[{"type": "LinearStatic", "name": n_, "loads": [{"pattern": n_, "scale": 1.0}]} for n_ in ["AX", "Z", "Y", "T"]],
    schema=5,
), {"kind": "analytical", "source": "Cantilever formulas, with properties computed in tools/gen_cases.py: rectangles by parallel axes, discs by quadrature",
    "derivation": ["u = P L/(E A)", "delta = P L^3/(3 E I) + P L/(G As)", "theta_x = T L/(G J)",
                   "As and thin-wall J follow the rules of decision 0017, which this case fixes but does not prove against SAP2000"]}, exp_s)

# ---------------------------------------------------------------- areas
CLOSED_AREA = "linear-closed-form-area-v1"
MESH_TOL = "mesh-convergence-v1"


def grid(prefix, nx, ny, x_of, y_of, z_of=lambda i, j: 0.0, restraint=lambda i, j: None):
    joints = [J(f"{prefix}{i}_{j}", x_of(i, j), y_of(i, j), z_of(i, j), restraint(i, j)) for j in range(ny + 1) for i in range(nx + 1)]
    areas = [{"name": f"{prefix}A{i}_{j}", "section": "SH", "joints": [f"{prefix}{i}_{j}", f"{prefix}{i + 1}_{j}",
                                                                       f"{prefix}{i + 1}_{j + 1}", f"{prefix}{i}_{j + 1}"]}
             for j in range(ny) for i in range(nx)]
    return joints, areas


# Exact states on a distorted mesh: uniaxial tension and pure bending of a strip,
# held at one end. The inner joints are moved on purpose.
Ls_, bs_, ts_ = 4.0, 1.0, 0.1
Fs_, Ms_ = 300_000.0, 12_000.0
Ess_ = dict(name="SH", material="STEEL", thickness=ts_)
Is_ = bs_ * ts_**3 / 12
As_ = bs_ * ts_
EAs, EIs = E * As_, E * Is_
xd = [0.0, 1.3, 2.4, Ls_]
yd = lambda i, j: bs_ * j / 2 + (0.13 if j == 1 and 0 < i < 3 else 0.0) * (1 if i == 1 else -1)
HOLD = [True, False, True, True, False, True]  # x and rotations that would make a uniaxial state impossible


def held_end(i, j):
    # Statically determinate hold of the strip's end: UX and rotations for
    # bending; UY only at one corner, so Poisson contraction stays free.
    if i != 0:
        return None
    r = [True, j == 0, True, True, True, True]
    return r


jt, at = grid("T", 3, 2, lambda i, j: xd[i], yd, restraint=held_end)



def held_bending(i, j):
    # Only what a free strip in pure bending allows: all sections keep RY = 0 at
    # x = 0, and one point fixes the rest, so the anticlastic curvature is free.
    # A clamped edge would forbid it, and then M22 is not zero.
    return [True, True, j == 1, j == 1, True, True] if i == 0 else None


jb, ab = grid("B", 3, 2, lambda i, j: xd[i], lambda i, j: yd(i, j) + 3.0, restraint=held_bending)
# Consistent edge loads: tension in equal shares by tributary length; end moment
# about Y per unit width, on the free edge.
edge = [0.25, 0.5, 0.25]
loads_t = [{"pattern": "TEN", "joint": f"T3_{j}", "values": [Fs_ * edge[j], 0, 0, 0, 0, 0]} for j in range(3)]
loads_b = [{"pattern": "BEN", "joint": f"B3_{j}", "values": [0, 0, 0, 0, Ms_ * edge[j], 0]} for j in range(3)]
sig_t = Fs_ / bs_
write("V-SHELL-001", "Exact states on a distorted mesh: tension and pure bending", ["F03-001", "F03-002", "F18-009"], model(
    "V-SHELL-001 exact shell states",
    jt + jb, [], [SEC], [{"name": "TEN"}, {"name": "BEN"}],
    joint_loads=loads_t + loads_b,
    cases=[{"type": "LinearStatic", "name": n_, "loads": [{"pattern": n_, "scale": 1.0}]} for n_ in ["TEN", "BEN"]],
    schema=5, area_sections=[Ess_], areas=at + ab,
), {"kind": "analytical", "source": "Uniaxial tension and pure bending of a strip: constant strain and constant curvature, which the element must reproduce exactly",
    "derivation": ["u = F L/(E t b), lateral contraction -nu u b/L", "F11 = F/b, F22 = F12 = 0",
                   "theta = M L/(E I), w = -M L^2/(2 E I) for a moment about +Y", "M11 = -M/b on the local axes of the strip, with +3 = +Z"]}, [
    exp("joint_displacement", "TEN", "T3_1", "UX", Fs_ * Ls_ / EAs, "m"),
    exp("joint_displacement", "TEN", "T1_0", "UX", Fs_ * xd[1] / EAs, "m"),
    exp("joint_displacement", "TEN", "T3_2", "UY", -NU * Fs_ / (E * ts_) * bs_ * 1 / bs_, "m"),
    exp("joint_reaction", "TEN", "T0_1", "FX", -Fs_ * 0.5, "N"),
    exp("area_center", "TEN", "TA1_0", "F11", sig_t, "N/m"),
    exp("area_center", "TEN", "TA1_0", "F22", 0.0, "N/m"),
    exp("area_center", "TEN", "TA1_0", "F12", 0.0, "N/m"),
    exp("joint_displacement", "BEN", "B3_1", "RY", Ms_ * Ls_ / EIs, "rad"),
    exp("joint_displacement", "BEN", "B3_1", "UZ", -Ms_ * Ls_**2 / (2 * EIs), "m"),
    # Anticlastic: w = -k x^2/2 + nu k (y - y0)^2/2, with y0 at the mid joint held.
    exp("joint_displacement", "BEN", "B1_0", "UZ", -Ms_ * xd[1]**2 / (2 * EIs) + NU * (Ms_ / EIs) * (bs_ / 2)**2 / 2, "m"),
    exp("area_center", "BEN", "BA1_0", "M11", Ms_ / bs_, "N*m/m"),
    exp("area_center", "BEN", "BA1_0", "M22", 0.0, "N*m/m"),
    exp("area_center", "BEN", "BA1_0", "V13", 0.0, "N/m"),
], tol=CLOSED_AREA)

# Laminated area section (decision 0039): a skin-core-skin stack. Its A and D are
# layer sums, far from E t and E t^3/12 of any single layer, and the stack is
# symmetric, so there is no coupling for the element to drop. One element with
# imposed constant strain and constant curvature: both are exact, and the section
# forces are the layer sums themselves.
LAM_T, SKIN_T, CORE_T = 0.2, 0.01, 0.18
E_SKIN, E_CORE = 200e9, 10e9
Q_SKIN, Q_CORE = E_SKIN / (1 - NU**2), E_CORE / (1 - NU**2)
LAM_A11 = 2 * Q_SKIN * SKIN_T + Q_CORE * CORE_T
z0_, z1_, z2_, z3_ = -LAM_T / 2, -LAM_T / 2 + SKIN_T, LAM_T / 2 - SKIN_T, LAM_T / 2
LAM_D11 = (Q_SKIN * (z1_**3 - z0_**3) + Q_CORE * (z2_**3 - z1_**3) + Q_SKIN * (z3_**3 - z2_**3)) / 3
LAM_MATS = [{"name": "STEEL", "e": E, "nu": NU, "unit_weight": 0.0},
            {"name": "SKIN", "e": E_SKIN, "nu": NU, "unit_weight": 0.0},
            {"name": "CORE", "e": E_CORE, "nu": NU, "unit_weight": 0.0}]
LAM_SEC = {"name": "SH", "material": "STEEL", "thickness": LAM_T,
           "layers": [{"thickness": SKIN_T, "material": "SKIN"},
                      {"thickness": CORE_T, "material": "CORE"},
                      {"thickness": SKIN_T, "material": "SKIN"}]}
EPS_, KAP_ = 1e-3, 1e-3
# Every imposed component is restrained too: the solver needs the DOF held.
LAM_REST = [True, True, True, True, True, False]
lam_joints = [J("1", 0, 0, 0, FIX), J("2", 1, 0, 0, LAM_REST), J("3", 1, 1, 0, LAM_REST),
              J("4", 0, 1, 0, LAM_REST)]
lam_areas = [{"name": "A", "joints": ["1", "2", "3", "4"], "section": "SH"}]
imp_t = [{"pattern": "TEN", "joint": "1", "values": [0, 0, 0, 0, 0, 0]},
         {"pattern": "TEN", "joint": "2", "values": [EPS_, 0, 0, 0, 0, 0]},
         {"pattern": "TEN", "joint": "3", "values": [EPS_, -NU * EPS_, 0, 0, 0, 0]},
         {"pattern": "TEN", "joint": "4", "values": [0, -NU * EPS_, 0, 0, 0, 0]}]
# Bending: kappa = (k, -nu k, 0), the anticlastic state a plate takes when its
# edges are free to contract. Every rotation is imposed, because the element
# recovers M = D kappa from the rotations alone; w is bilinear, so the element
# carries some shear, and only the moments are checked.
imp_b = [{"pattern": "BEN", "joint": "1", "values": [0, 0, 0, 0, 0, 0]},
         {"pattern": "BEN", "joint": "2", "values": [0, 0, -KAP_ / 2, 0, KAP_, 0]},
         {"pattern": "BEN", "joint": "3", "values": [0, 0, -KAP_ / 2, NU * KAP_, KAP_, 0]},
         {"pattern": "BEN", "joint": "4", "values": [0, 0, 0, NU * KAP_, 0, 0]}]
write("V-SHELL-006", "Laminated area: constant strain and constant curvature", ["F03-004"], model(
    "V-SHELL-006 laminated area",
    lam_joints, [], [], [{"name": "TEN"}, {"name": "BEN"}],
    cases=[{"type": "LinearStatic", "name": n_, "loads": [{"pattern": n_, "scale": 1.0}]} for n_ in ["TEN", "BEN"]],
    schema=10, materials=LAM_MATS, area_sections=[LAM_SEC], areas=lam_areas,
    imposed=imp_t + imp_b,
), {"kind": "analytical",
    "source": "Laminated section under imposed constant strain and constant curvature: N = A eps and M = D kappa, with A and D the layer sums",
    "derivation": ["Q = E/(1-nu^2), A = sum Q t, D = sum Q (z1^3 - z0^3)/3, z from the mid-plane",
                   "TEN: u = (eps x, -nu eps y) gives N11 = eps (1-nu^2) A11, N22 = N12 = 0",
                   "BEN: w = -k x^2/2, theta_x = k x, theta_y = -nu k y gives kappa = (k, -nu k, 0)",
                   "M11 = (1 - nu^2) D11 k and M22 = M12 = 0: the anticlastic state, at no energy cost",
                   "the corner at x = 0 carries half of the edge: R = -N11 / 2"]}, [
    exp("area_center", "TEN", "A", "F11", EPS_ * (1 - NU**2) * LAM_A11, "N/m"),
    exp("area_center", "TEN", "A", "F22", 0.0, "N/m"),
    exp("area_center", "TEN", "A", "F12", 0.0, "N/m"),
    exp("joint_reaction", "TEN", "1", "FX", -0.5 * EPS_ * (1 - NU**2) * LAM_A11, "N"),
    exp("area_center", "BEN", "A", "M11", (1 - NU**2) * KAP_ * LAM_D11, "N*m/m"),
    exp("area_center", "BEN", "A", "M22", 0.0, "N*m/m"),
    exp("area_center", "BEN", "A", "M12", 0.0, "N*m/m"),
], tol=CLOSED_AREA)

# Wall bending in its plane: one row of elements, exact with the incompatible
# modes (a plain bilinear membrane locks here). Then a tip shear at a fine mesh.
Lw, Hw, tw3, Mw = 6.0, 1.0, 0.2, 60_000.0
Iw = tw3 * Hw**3 / 12
Aw = tw3 * Hw
wall = dict(name="SH", material="STEEL", thickness=tw3, behavior="Membrane")
MEM = [False, False, True, True, True, False]


def wall_grid(prefix, nx, ny, y0):
    def rest(i, j):
        if i == 0:
            return [True, j == 0, True, True, True, False]
        return MEM
    return grid(prefix, nx, ny, lambda i, j: Lw * i / nx, lambda i, j: y0 + Hw * j / ny, restraint=rest)


jwm, awm = wall_grid("M", 6, 1, 0.0)
jws, aws = wall_grid("S", 24, 4, 3.0)
loads_w = [{"pattern": "BM", "joint": "M6_0", "values": [Mw / Hw, 0, 0, 0, 0, 0]},
           {"pattern": "BM", "joint": "M6_1", "values": [-Mw / Hw, 0, 0, 0, 0, 0]}]
Vw = 40_000.0
loads_w += [{"pattern": "TIP", "joint": f"S24_{j}", "values": [0, Vw * w_, 0, 0, 0, 0]}
            for j, w_ in enumerate([0.125, 0.25, 0.25, 0.25, 0.125])]
d_tim = Vw * Lw**3 / (3 * E * Iw) + 1.2 * Vw * Lw / (G * Aw)
write("V-SHELL-002", "Wall in plane: pure bending, exact in one row of elements", ["F03-003"], model(
    "V-SHELL-002 wall in pure bending",
    jwm, [], [SEC], [{"name": "BM"}],
    joint_loads=[l_ for l_ in loads_w if l_["pattern"] == "BM"], schema=5, area_sections=[wall], areas=awm,
), {"kind": "analytical", "source": "Beam in pure bending: the incompatible modes reproduce it exactly on rectangles",
    "derivation": ["M = +F H about +Z: forces +F at y = 0 and -F at y = H", "delta = M L^2/(2 E I), I = t H^3/12",
                   "the bottom fiber stretches: u = M L/(E I) H/2", "within the small stiffening of the drilling term"]}, [
    exp("joint_displacement", "LC1", "M6_0", "UY", Mw * Lw**2 / (2 * E * Iw), "m"),
    exp("joint_displacement", "LC1", "M6_1", "UY", Mw * Lw**2 / (2 * E * Iw), "m"),
    exp("joint_displacement", "LC1", "M6_0", "UX", Mw * Lw / (E * Iw) * (Hw / 2), "m"),
], tol="drilling-penalty-v1")
write("V-SHELL-003", "Wall in plane: tip shear against Timoshenko beam theory, mesh 24 x 4", ["F03-003", "F06-011"], model(
    "V-SHELL-003 wall under tip shear",
    jws, [], [SEC], [{"name": "TIP"}],
    joint_loads=[l_ for l_ in loads_w if l_["pattern"] == "TIP"], schema=5, area_sections=[wall], areas=aws,
), {"kind": "analytical", "source": "Timoshenko cantilever with k = 5/6; not exact for the wall, whose free-end and support effects decay locally",
    "derivation": ["delta = V L^3/(3 E I) + 1.2 V L/(G A)", "1 % against this formula at this mesh: the tolerance is of the mesh"]}, [
    exp("joint_displacement", "LC1", "S24_2", "UY", d_tim, "m"),
], tol=MESH_TOL)


def navier(a_, D_, q_, terms=99):
    """Simply supported square plate, uniform load, center: Navier series."""
    s_ = 0.0
    for m_ in range(1, terms + 1, 2):
        for n_ in range(1, terms + 1, 2):
            sign = (-1) ** ((m_ + n_) // 2 - 1)
            s_ += sign / (m_ * n_ * (m_**2 + n_**2)**2)
    return 16 * q_ * a_**4 / (math.pi**6 * D_) * s_


ap, tp_, qp = 4.0, 0.02, 3_000.0
Dp_ = E * tp_**3 / (12 * (1 - NU**2))
Np = 16


def ss_rest(i, j):
    edge_x, edge_y = i in (0, Np), j in (0, Np)
    # Simple supports: UZ on every edge, in-plane held by the plate behavior.
    return [True, True, edge_x or edge_y, not edge_y, not edge_x, True] if edge_x or edge_y else [True, True, False, False, False, True]


def clamp_rest(i, j):
    edge = i in (0, Np) or j in (0, Np)
    return [True, True, edge, edge, edge, True]


plate_sec = dict(name="SH", material="STEEL", thickness=tp_, behavior="Plate")
jps, aps = grid("P", Np, Np, lambda i, j: ap * i / Np, lambda i, j: ap * j / Np, restraint=ss_rest)
jpc, apc = grid("C", Np, Np, lambda i, j: 10 + ap * i / Np, lambda i, j: ap * j / Np, restraint=clamp_rest)
Wss = navier(ap, Dp_, qp)
write("V-SHELL-004", "Thin square plates under uniform load: simply supported and clamped, mesh 16 x 16", ["F03-002", "F06-011"], model(
    "V-SHELL-004 square plates",
    jps + jpc, [], [SEC], [{"name": "Q"}], schema=5, area_sections=[plate_sec], areas=aps + apc,
    area_loads=[{"pattern": "Q", "area": a_["name"], "direction": "Gravity", "value": qp} for a_ in aps + apc],
), {"kind": "analytical", "source": "Navier series for the simply supported plate; 0.00126 q a^4/D for the clamped one (Timoshenko and Woinowsky-Krieger)",
    "derivation": ["D = E t^3/(12 (1 - nu^2)), a/t = 200", "tolerance of the mesh: 1 %"]}, [
    exp("joint_displacement", "LC1", f"P{Np // 2}_{Np // 2}", "UZ", -Wss, "m"),
    exp("joint_displacement", "LC1", f"C{Np // 2}_{Np // 2}", "UZ", -0.00126 * qp * ap**4 / Dp_, "m"),
], tol=MESH_TOL)

# A free shell element has its six rigid-body modes and no more: drilling included.
write("V-MECH-009", "One shell element with no supports", ["F03-001", "F08", "stability"], model(
    "V-MECH-009 free shell",
    [J("A", 0, 0, 0), J("B", 2, 0, 0), J("C", 2, 2, 0), J("D", 0, 2, 0)], [], [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "C", "values": [0, 0, -P, 0, 0, 0]}], schema=5,
    area_sections=[dict(name="SH", material="STEEL", thickness=0.2)],
    areas=[{"name": "Q", "section": "SH", "joints": ["A", "B", "C", "D"]}],
), {"kind": "analytical", "source": "A free body has six rigid-body modes; a spurious drilling mode would add more", "derivation": ["nullity(K) = 6"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 6 (exact)"}])

# Scordelis-Lo roof: a classic shell benchmark that mixes membrane and bending.
Rr, Lr_, tr, phi, qr_ = 25.0, 50.0, 0.25, math.radians(40.0), 90.0
Er, nur = 4.32e8, 0.0
Nr = 16
sec_r = dict(name="SH", material="ROOF", thickness=tr)
mat_r = [{"name": "ROOF", "e": Er, "nu": nur, "unit_weight": 0.0}]
x_r = lambda i, j: Lr_ / 2 * i / Nr
ang = lambda j: phi * j / Nr


def roof_rest(i, j):
    # Quarter model: diaphragm at x = 0; symmetry at x = L/2 and at the crown.
    r = [False] * 6
    if i == 0:
        r[1] = r[2] = True
        r[3] = True
    if i == Nr:
        r[0] = True
        r[4] = r[5] = True
    if j == 0:
        r[1] = True
        r[3] = r[5] = True
    return r


jr, ar = grid("R", Nr, Nr, x_r, lambda i, j: Rr * math.sin(ang(j)), lambda i, j: Rr * math.cos(ang(j)) - Rr, roof_rest)
write("V-SHELL-005", "Scordelis-Lo roof, quarter model, mesh 16 x 16", ["F03-001", "F03-002", "F06-011"], model(
    "V-SHELL-005 Scordelis-Lo roof",
    jr, [], [], [{"name": "G"}], materials=mat_r, schema=5, area_sections=[sec_r], areas=ar,
    area_loads=[{"pattern": "G", "area": a_["name"], "direction": "Gravity", "value": qr_} for a_ in ar],
), {"kind": "analytical", "source": "MacNeal and Harder (1985): vertical displacement at the midside of the free edge, 0.3024 in the model's units",
    "derivation": ["reference from a converged solution, not a closed form", "tolerance of the mesh: 1 %"]}, [
    exp("joint_displacement", "LC1", f"R{Nr}_{Nr}", "UZ", -0.3024, "m"),
], tol=MESH_TOL)

# ---------------------------------------------------------------- triangles
NWT, NPT, NRT = (120, 20), 24, 40


def split(areas, nx):
    """Each quadrilateral into two triangles, with alternating diagonals so the mesh has no bias."""
    out = []
    for k, a_ in enumerate(areas):
        n0, n1, n2, n3 = a_["joints"]
        along = (k % nx + k // nx) % 2 == 0
        pair = [[n0, n1, n2], [n0, n2, n3]] if along else [[n0, n1, n3], [n1, n2, n3]]
        out += [{"name": a_["name"] + s_, "section": "SH", "joints": j_} for s_, j_ in zip("ab", pair)]
    return out


# The strips of V-SHELL-001, in triangles. A third strip mixes both shapes, and
# two fixed triangles receive a load: each joint takes a third, in any plane.
jx, ax = grid("X", 3, 2, lambda i, j: xd[i], lambda i, j: yd(i, j) + 6.0, restraint=held_end)
amix = [a_ for k_, a_ in enumerate(ax) if k_ % 3 != 1] + split([a_ for k_, a_ in enumerate(ax) if k_ % 3 == 1], 1)
loads_x = [{"pattern": "MIX", "joint": f"X3_{j}", "values": [Fs_ * edge[j], 0, 0, 0, 0, 0]} for j in range(3)]
FIXED = [True] * 6
jq = [J("HA", 0, 0, 20, FIXED), J("HB", 3, 0, 20, FIXED), J("HC", 0, 2, 20, FIXED),
      J("IA", 0, 0, 30, FIXED), J("IB", 2, 0, 30, FIXED), J("IC", 0, 1, 31, FIXED)]
aq = [{"name": "HT", "section": "SH", "joints": ["HA", "HB", "HC"]},
      {"name": "IT", "section": "SH", "joints": ["IA", "IB", "IC"]}]
qt = 1_200.0
write("V-TRI-001", "Three-node shell: exact states on a distorted mesh, mixed with four-node elements, and load shares", ["F03-001", "F03-002", "F18-009"], model(
    "V-TRI-001 exact triangle states",
    jt + jb + jx + jq, [], [SEC], [{"name": n_} for n_ in ["TEN", "BEN", "MIX", "Q"]],
    joint_loads=loads_t + loads_b + loads_x,
    cases=[{"type": "LinearStatic", "name": n_, "loads": [{"pattern": n_, "scale": 1.0}]} for n_ in ["TEN", "BEN", "MIX", "Q"]],
    schema=6, area_sections=[Ess_], areas=split(at, 3) + split(ab, 3) + amix + aq,
    area_loads=[{"pattern": "Q", "area": "HT", "direction": "Gravity", "value": qt},
                {"pattern": "Q", "area": "IT", "direction": "Local3", "value": qt}],
), {"kind": "analytical", "source": "Same closed forms as V-SHELL-001: constant strain and constant curvature, which the element must reproduce exactly",
    "derivation": ["u = F L/(E t b), F11 = F/b", "theta = M L/(E I), M11 = M/b", "the third strip has the same states across both shapes",
                   "a uniform load gives each joint of a triangle q A/3", "inclined triangle: A = sqrt(2), normal (0, -1, 1)/sqrt(2), so the reaction per joint is q/3 in +Y and -Z"]}, [
    exp("joint_displacement", "TEN", "T3_1", "UX", Fs_ * Ls_ / EAs, "m"),
    exp("joint_displacement", "TEN", "T1_0", "UX", Fs_ * xd[1] / EAs, "m"),
    exp("joint_displacement", "TEN", "T3_2", "UY", -NU * Fs_ / (E * ts_), "m"),
    exp("joint_reaction", "TEN", "T0_1", "FX", -Fs_ * 0.5, "N"),
    exp("area_center", "TEN", "TA1_0a", "F11", sig_t, "N/m"),
    exp("area_center", "TEN", "TA1_0b", "F22", 0.0, "N/m"),
    exp("area_center", "TEN", "TA1_0a", "F12", 0.0, "N/m"),
    exp("joint_displacement", "BEN", "B3_1", "RY", Ms_ * Ls_ / EIs, "rad"),
    exp("joint_displacement", "BEN", "B3_1", "UZ", -Ms_ * Ls_**2 / (2 * EIs), "m"),
    exp("joint_displacement", "BEN", "B1_0", "UZ", -Ms_ * xd[1]**2 / (2 * EIs) + NU * (Ms_ / EIs) * (bs_ / 2)**2 / 2, "m"),
    exp("area_center", "BEN", "BA1_0a", "M11", Ms_ / bs_, "N*m/m"),
    exp("area_center", "BEN", "BA1_0b", "M22", 0.0, "N*m/m"),
    exp("area_center", "BEN", "BA1_0a", "V13", 0.0, "N/m"),
    exp("joint_displacement", "MIX", "X3_1", "UX", Fs_ * Ls_ / EAs, "m"),
    exp("joint_displacement", "MIX", "X3_2", "UY", -NU * Fs_ / (E * ts_), "m"),
    exp("area_center", "MIX", "XA0_0", "F11", sig_t, "N/m"),
    exp("area_center", "MIX", "XA1_0a", "F11", sig_t, "N/m"),
    exp("joint_reaction", "Q", "HB", "FZ", qt * 3.0 / 3, "N"),
    exp("joint_reaction", "Q", "IC", "FY", qt / 3, "N"),
    exp("joint_reaction", "Q", "IB", "FZ", -qt / 3, "N"),
], tol=CLOSED_AREA)

jwt, awt = wall_grid("S", NWT[0], NWT[1], 3.0)
loads_wt = [{"pattern": "TIP", "joint": f"S{NWT[0]}_{j}", "values": [0, Vw * (0.5 if j in (0, NWT[1]) else 1.0) / NWT[1], 0, 0, 0, 0]}
            for j in range(NWT[1] + 1)]
write("V-TRI-002", f"Three-node shell, wall in plane: tip shear against Timoshenko beam theory, mesh {NWT[0]} x {NWT[1]}", ["F03-003", "F06-011"], model(
    "V-TRI-002 triangular wall under tip shear",
    jwt, [], [SEC], [{"name": "TIP"}],
    joint_loads=loads_wt, schema=6, area_sections=[wall], areas=split(awt, NWT[0]),
), {"kind": "analytical", "source": "Timoshenko cantilever with k = 5/6, as V-SHELL-003",
    "derivation": ["delta = V L^3/(3 E I) + 1.2 V L/(G A)", "constant-strain membranes are stiff in bending: this mesh is what reaches the 1 % of the mesh tolerance"]}, [
    exp("joint_displacement", "LC1", f"S{NWT[0]}_{NWT[1] // 2}", "UY", d_tim, "m"),
], tol=MESH_TOL)


def plates_of(n_):
    # A quarter of each plate: symmetry at i, j = n_, where the center is.
    def ss(i, j):
        support = i == 0 or j == 0
        return [True, True, support, (i == 0 and j != 0) or j == n_, (j == 0 and i != 0) or i == n_, True]

    def cl(i, j):
        support = i == 0 or j == 0
        return [True, True, support, support or j == n_, support or i == n_, True]
    js_, as_ = grid("P", n_, n_, lambda i, j: ap / 2 * i / n_, lambda i, j: ap / 2 * j / n_, restraint=ss)
    jc_, ac_ = grid("C", n_, n_, lambda i, j: 10 + ap / 2 * i / n_, lambda i, j: ap / 2 * j / n_, restraint=cl)
    return js_ + jc_, split(as_, n_) + split(ac_, n_)


jpt, apt = plates_of(NPT)
write("V-TRI-003", f"Three-node shell: thin square plates under uniform load, quarter model, mesh {NPT} x {NPT} x 2", ["F03-002", "F06-011"], model(
    "V-TRI-003 triangular plates",
    jpt, [], [SEC], [{"name": "Q"}], schema=6, area_sections=[plate_sec], areas=apt,
    area_loads=[{"pattern": "Q", "area": a_["name"], "direction": "Gravity", "value": qp} for a_ in apt],
), {"kind": "analytical", "source": "Navier series for the simply supported plate; 0.00126 q a^4/D for the clamped one (Timoshenko and Woinowsky-Krieger)",
    "derivation": ["D = E t^3/(12 (1 - nu^2)), a/t = 200", "tolerance of the mesh: 1 %"]}, [
    exp("joint_displacement", "LC1", f"P{NPT}_{NPT}", "UZ", -Wss, "m"),
    exp("joint_displacement", "LC1", f"C{NPT}_{NPT}", "UZ", -0.00126 * qp * ap**4 / Dp_, "m"),
], tol=MESH_TOL)


def roof_of(n_):
    def rest(i, j):
        r = [False] * 6
        if i == 0:
            r[1] = r[2] = r[3] = True
        if i == n_:
            r[0] = r[4] = r[5] = True
        if j == 0:
            r[1] = r[3] = r[5] = True
        return r
    th = lambda j: phi * j / n_
    js_, as_ = grid("R", n_, n_, lambda i, j: Lr_ / 2 * i / n_, lambda i, j: Rr * math.sin(th(j)), lambda i, j: Rr * math.cos(th(j)) - Rr, rest)
    return js_, split(as_, n_)


jrt, art = roof_of(NRT)
write("V-TRI-004", f"Three-node shell: Scordelis-Lo roof, quarter model, mesh {NRT} x {NRT} x 2", ["F03-001", "F03-002", "F06-011"], model(
    "V-TRI-004 triangular Scordelis-Lo roof",
    jrt, [], [], [{"name": "G"}], materials=mat_r, schema=6, area_sections=[sec_r], areas=art,
    area_loads=[{"pattern": "G", "area": a_["name"], "direction": "Gravity", "value": qr_} for a_ in art],
), {"kind": "analytical", "source": "MacNeal and Harder (1985): vertical displacement at the midside of the free edge, 0.3024 in the model's units",
    "derivation": ["reference from a converged solution, not a closed form", "tolerance of the mesh: 1 %"]}, [
    exp("joint_displacement", "LC1", f"R{NRT}_{NRT}", "UZ", -0.3024, "m"),
], tol=MESH_TOL)

# A free triangle has its six rigid-body modes and no more.
write("V-MECH-010", "One three-node shell element with no supports", ["F03-001", "F08", "stability"], model(
    "V-MECH-010 free triangle",
    [J("A", 0, 0, 0), J("B", 2, 0, 0), J("C", 0.5, 2, 0)], [], [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "C", "values": [0, 0, -P, 0, 0, 0]}], schema=6,
    area_sections=[dict(name="SH", material="STEEL", thickness=0.2)],
    areas=[{"name": "T", "section": "SH", "joints": ["A", "B", "C"]}],
), {"kind": "analytical", "source": "A free body has six rigid-body modes; a spurious mode of the element would add more", "derivation": ["nullity(K) = 6"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 6 (exact)"}])

# Two pinned bars meeting at C, with C free out of their plane: after the
# releases, its UY diagonal is only rounding, which a pivot test on the matrix
# scaled by its own diagonal takes for a sound pivot (decision 0025).
write("V-MECH-011", "Joint of two pinned bars, free out of their plane", ["F04-003", "F08", "stability"], model(
    "V-MECH-011 pinned bars out of plane",
    [J("A", 0, 0, 0, FIX), J("B", 4, 0, 0, FIX), J("C", *Ct, [False, False, False, True, True, True])],
    [{"name": "T1", "i": "A", "j": "C", "section": "TR", "releases": truss_rel},
     {"name": "T2", "i": "B", "j": "C", "section": "TR", "releases": truss_rel}],
    [ST], [{"name": "F"}],
    joint_loads=[{"pattern": "F", "joint": "C", "values": [Ft[0], 1000.0, Ft[2], 0, 0, 0]}], schema=2,
), {"kind": "analytical", "source": "Bars pinned in bending at both ends carry only axial force: none out of their plane",
    "derivation": ["the stiffness of C along Y is zero", "the model is a mechanism, whatever the load"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "joint C UY"}])

# ---------------------------------------------------------------- modes
MOD_TOL = "modes-closed-form-v1"

# A triangle's mass goes in equal thirds: on three equal springs, the whole
# element moves as one, whatever its stiffness.
kt_, rhot_, Att_ = 1.0e6, 2500.0, 3.0
held_z = [True, True, False, True, True, True]
jmt = [dict(J(n_, x_, y_, 0, held_z), springs=[0, 0, kt_, 0, 0, 0]) for n_, x_, y_ in [("A", 0, 0), ("B", 3, 0), ("C", 0, 2)]]
write("V-TRI-005", "Three-node shell: its mass in equal thirds, one rigid mode on springs", ["F03-001", "F09-001"], model(
    "V-TRI-005 triangle on springs",
    jmt, [], [], [{"name": "L"}], materials=[{"name": "M", "e": E, "nu": NU, "unit_weight": 0.0, "mass_density": rhot_}],
    cases=[{"type": "Modal", "name": "M", "modes": 1}], schema=6,
    area_sections=[dict(name="SH", material="M", thickness=0.2)],
    areas=[{"name": "T", "section": "SH", "joints": ["A", "B", "C"]}],
), {"kind": "analytical", "source": "One degree of freedom: T = 2 pi sqrt(m/k) with m = rho t A/3 per joint",
    "derivation": ["rho t A / 3 = 2500 x 0.2 x 3 / 3 = 500 kg", "a uniform UZ does not strain the element"]}, [
    exp("modal_period", "M", "1", "", 2 * math.pi * math.sqrt(rhot_ * 0.2 * Att_ / 3 / kt_), "s"),
    exp("modal_mass_ratio", "M", "1", "Z", 1.0, "1"),
], tol=MOD_TOL)


def JM(name, x, y, z, r=None, mass=None):
    d = J(name, x, y, z, r)
    if mass:
        d["added_mass"] = mass
    return d


# Cantilever with a tip mass: one translation in each bending plane, and a third
# period, axial. Massless beam, so each period is a closed form.
Lt_, Mt_ = 3.0, 500.0
KB = dict(SEC, name="B")
Tz = 2 * math.pi * math.sqrt(Mt_ * Lt_**3 / (3 * E * I))
Tx = 2 * math.pi * math.sqrt(Mt_ * Lt_ / (E * A))
# Two-storey shear building on rigid floors: 2 x 2 in each plan direction.
Hb, mb1, mb2 = 3.0, 8_000.0, 5_000.0
kb_x = 4 * 12 * E * C1["i33"] / Hb**3
FL = [False, False, True, True, True, False]
plan2 = [(0.0, 0.0), (6.0, 0.0), (6.0, 4.0), (0.0, 4.0)]


def two_dof(k_, m1, m2):
    """Shear frame with equal storeys: closed-form roots of the 2 x 2 problem."""
    a, b, c = m1 * m2, -(2 * k_ * m2 + k_ * m1), k_ * k_
    disc = math.sqrt(b * b - 4 * a * c)
    return (-b - disc) / (2 * a), (-b + disc) / (2 * a)


l1, l2 = two_dof(kb_x, mb1, mb2)
jj_m = [J(f"G{k_}", x_, y_, 0, FIX) for k_, (x_, y_) in enumerate(plan2)]
jj_m += [JM(f"A{k_}", x_, y_, Hb, FL, [mb1 / 4, mb1 / 4, 0, 0, 0, 0]) for k_, (x_, y_) in enumerate(plan2)]
jj_m += [JM(f"B{k_}", x_, y_, 2 * Hb, FL, [mb2 / 4, mb2 / 4, 0, 0, 0, 0]) for k_, (x_, y_) in enumerate(plan2)]
ff_m = [{"name": f"C{lv}{k_}", "i": f"{b_}{k_}", "j": f"{lv}{k_}", "section": "SQ"} for lv, b_ in (("A", "G"), ("B", "A")) for k_ in range(4)]
kb_sq = 4 * 12 * E * SQ["i33"] / Hb**3
l1, l2 = two_dof(kb_sq, mb1, mb2)
# Translation modes in X and Y are equal here (square columns): check by mass
# ratio with their sum. Shape of mode 1: (a, 1) with a = (k2) / (k1 + k2 - m1 l).
write("V-MOD-001", "Modes: cantilever with tip mass", ["F09-001", "F07-001"], model(
    "V-MOD-001 tip mass",
    [J("A", 0, 0, 0, FIX), JM("B", Lt_, 0, 0, None, [Mt_, 0, Mt_, 0, 0, 0])],
    [{"name": "F1", "i": "A", "j": "B", "section": "B"}],
    [KB], [], cases=[{"type": "LinearStatic", "name": "NONE", "loads": []}, {"type": "Modal", "name": "M", "modes": 2}],
    schema=5,
), {"kind": "analytical", "source": "One mass on a massless cantilever; mass on two DOFs, so exactly two modes exist",
    "derivation": ["T = 2 pi sqrt(M L^3/(3 E I)) in bending", "T = 2 pi sqrt(M L/(E A)) axially, with mass only in X and Z: bending in Z and axial X"]}, [
    exp("modal_period", "M", "1", "", Tz, "s"),
    exp("modal_period", "M", "2", "", Tx, "s"),
    exp("modal_mass_ratio", "M", "1", "Z", 1.0, "1"),
    exp("modal_mass_ratio", "M", "2", "X", 1.0, "1"),
], tol=MOD_TOL)
write("V-MOD-002", "Modes: two-storey shear building on rigid diaphragms", ["F09-001", "F09-003", "F07-001", "F04-005"], model(
    "V-MOD-002 shear building",
    jj_m, ff_m, [SQ], [], cases=[{"type": "Modal", "name": "M", "modes": 6}], schema=5,
    constraints=[{"kind": "Diaphragm", "name": "FA", "joints": [f"A{k_}" for k_ in range(4)]},
                 {"kind": "Diaphragm", "name": "FB", "joints": [f"B{k_}" for k_ in range(4)]}],
), {"kind": "analytical", "source": "2 x 2 shear frame per plan direction and in torsion: K = k [[2, -1], [-1, 1]], M = diag(m1, m2)",
    "derivation": ["m1 m2 l^2 - k (2 m2 + m1) l + k^2 = 0", "translation: k = 4 x 12 E I/H^3; square columns, so X and Y repeat",
                   "torsion about the plan center: k = sum(12 E I r^2/H^3 + G J/H), m = sum(m_i r^2), since the corner masses have polar inertia"]},
    [exp("modal_period", "M", str(k_ + 1), "", T_, "s") for k_, T_ in enumerate(sorted(
        [2 * math.pi / math.sqrt(v) for v in (l1, l1, l2, l2, *two_dof(
            4 * (12 * E * SQ["i33"] / Hb**3 * (3.0**2 + 2.0**2) + G * SQ["j"] / Hb), mb1 * 13.0, mb2 * 13.0))],
        reverse=True))], tol=MOD_TOL)

# Simply supported beam with distributed mass: frames and shells, by subdivision.
Lm5, rho5 = 8.0, 7850.0
MAT_M = [{"name": "STEEL", "e": E, "nu": NU, "unit_weight": 0.0, "mass_density": rho5}]
T1b = 2 / math.pi * Lm5**2 * math.sqrt(rho5 * A / (E * I))
write("V-MOD-003", "First period of a simply supported beam with distributed mass, 16 pieces", ["F09-001", "F07-002", "F01-006"], model(
    "V-MOD-003 distributed mass",
    [J("A", 0, 0, 0, [True, True, True, True, False, True]), J("B", Lm5, 0, 0, [False, True, True, False, False, True])],
    [{"name": "F1", "i": "A", "j": "B", "section": "B", "auto_mesh": {"segments": 16}}],
    [SEC], [], materials=MAT_M, cases=[{"type": "Modal", "name": "M", "modes": 1}], schema=5,
), {"kind": "analytical", "source": "omega_1 = (pi/L)^2 sqrt(E I/(rho A)); lumped masses converge to it with the mesh",
    "derivation": ["T = 2 L^2/pi sqrt(rho A/(E I))", "tolerance of the mesh: 0.5 %"]}, [
    exp("modal_period", "M", "1", "", T1b, "s"),
], tol="modes-mesh-v1")

# Plane frame of 10 bays and 9 storeys, kip and ft in the source. A stop on the
# eigenvalues alone left its vectors above the accepted residual (decision 0023).
bw_bays, bw_floors = 10, 9
bw_plane = [False, True, False, True, False, True]


def bw(i_, j_):
    return f"N{i_}_{j_}"


jj_bw = [J(bw(i_, j_), i_ * 20.0, 0, j_ * 10.0, FIX if j_ == 0 else bw_plane)
         for j_ in range(bw_floors + 1) for i_ in range(bw_bays + 1)]
ff_bw = [{"name": f"C{i_}_{j_}", "i": bw(i_, j_), "j": bw(i_, j_ + 1), "section": "BW"}
         for i_ in range(bw_bays + 1) for j_ in range(bw_floors)]
ff_bw += [{"name": f"V{i_}_{j_}", "i": bw(i_, j_), "j": bw(i_ + 1, j_), "section": "BW"}
          for j_ in range(1, bw_floors + 1) for i_ in range(bw_bays)]
write("V-MOD-004", "Modes of a 10-bay, 9-storey plane frame against published eigenvalues", ["F09-001", "F07-001"], model(
    "V-MOD-004 ten-bay frame",
    jj_bw, ff_bw, [{"name": "BW", "material": "M", "area": 3.0, "i33": 1.0, "i22": 1.0, "j": 1.0}], [],
    materials=[{"name": "M", "e": 432000.0, "nu": 0.3, "unit_weight": 0.0, "mass_density": 1.0}],
    cases=[{"type": "Modal", "name": "M", "modes": 3}], schema=7,
), {"kind": "published", "source": "Bathe and Wilson, Large eigenvalue problems in dynamic analysis, ASCE J. Eng. Mech. Div. 98(6), 1972, 1471-1485",
    "derivation": ["eigenvalues 0.589541, 5.52695, 16.5878 for A = 3, I = 1, E = 432000, mass 3 per unit length, lumped",
                   "T = 2 pi / sqrt(lambda); the tolerance follows the digits published"]},
    [exp("modal_period", "M", str(k_ + 1), "", 2 * math.pi / math.sqrt(v), "s") for k_, v in enumerate((0.589541, 5.52695, 16.5878))],
    tol="modes-published-v1", oracle={**ORACLE_PENDING, "independent": "published"})

# Spectrum on one mode: u = Sa/w^2, V = M Sa, M_base = V L. And two modes, with
# both combinations: u_i = phi_i Gamma_i Sa_i/w_i^2.
Sf = [[0.0, 2.0], [1.0, 4.0], [5.0, 4.0]]
sc_s = 9.80665
fn_s = {"name": "F", "points": Sf}


def sa_of(T_):
    return sc_s * (2.0 + 2.0 * T_ if T_ <= 1.0 else 4.0)


# Tip-mass mode: one DOF.
Tt_ = Tz
wt_ = 2 * math.pi / Tt_
at_ = sa_of(Tt_)
# Two-storey frame: X modes, closed form. Columns with I33 != I22, so that the X
# and Y modes do not repeat: SRSS is not invariant within a repeated pair.
kb_sq = 4 * 12 * E * C1["i33"] / Hb**3
l1, l2 = two_dof(kb_sq, mb1, mb2)
ff_s = [dict(f_, section="C1") for f_ in ff_m]
vals_w = [math.sqrt(l1), math.sqrt(l2)]


def mode_shape(l_):
    # K x = l M x, with k = kb_sq: first row (2 k - l m1) a = k b. Normalized in M.
    a_, b_ = kb_sq, 2 * kb_sq - l_ * mb1
    n_ = math.sqrt(mb1 * a_**2 + mb2 * b_**2)
    return a_ / n_, b_ / n_


phi1, phi2 = mode_shape(l1), mode_shape(l2)
gam = [mb1 * p_[0] + mb2 * p_[1] for p_ in (phi1, phi2)]
Ts = [2 * math.pi / w_ for w_ in vals_w]
Sas = [sa_of(T_) for T_ in Ts]
u1m = [p_[0] * g_ * s_ / w_**2 for p_, g_, s_, w_ in zip((phi1, phi2), gam, Sas, vals_w)]
u2m = [p_[1] * g_ * s_ / w_**2 for p_, g_, s_, w_ in zip((phi1, phi2), gam, Sas, vals_w)]
z5 = 0.05


def rho_cqc(a_, b_):
    r = a_ / b_
    return 8 * z5**2 * (1 + r) * r**1.5 / ((1 - r**2)**2 + 4 * z5**2 * r * (1 + r)**2)


r12 = rho_cqc(vals_w[0], vals_w[1])
srss = lambda v: math.sqrt(v[0]**2 + v[1]**2)
cqc = lambda v: math.sqrt(v[0]**2 + v[1]**2 + 2 * r12 * v[0] * v[1])
base_x = [g_ * s_ * p_ for g_, s_, p_ in zip(gam, Sas, (1, 1))]
kc_ = kb_sq / 4
write("V-SPEC-001", "Response spectrum: one mode, and two modes with SRSS and CQC", ["F10-001", "F10-002", "F09-003"], model(
    "V-SPEC-001 response spectrum",
    jj_m + [J("C0", 40, 0, 0, FIX), JM("C1", 40 + Lt_, 0, 0, None, [0, 0, Mt_, 0, 0, 0])],
    ff_s + [{"name": "CANT", "i": "C0", "j": "C1", "section": "B"}],
    [C1, KB], [],
    cases=[{"type": "Modal", "name": "M", "modes": 7},
           {"type": "ResponseSpectrum", "name": "RX", "modal_case": "M", "function": "F", "direction": "X", "scale": sc_s, "combination": "Srss", "damping": z5},
           {"type": "ResponseSpectrum", "name": "RXC", "modal_case": "M", "function": "F", "direction": "X", "scale": sc_s, "combination": "Cqc", "damping": z5},
           {"type": "ResponseSpectrum", "name": "RZ", "modal_case": "M", "function": "F", "direction": "Z", "scale": sc_s, "combination": "Srss", "damping": z5}],
    schema=5, spectra=[fn_s],
    constraints=[{"kind": "Diaphragm", "name": "FA", "joints": [f"A{k_}" for k_ in range(4)]},
                 {"kind": "Diaphragm", "name": "FB", "joints": [f"B{k_}" for k_ in range(4)]}],
), {"kind": "analytical", "source": "Modal superposition of the closed-form modes; CQC with Der Kiureghian's rho",
    "derivation": ["u_i = phi_i Gamma_i Sa(T_i)/w_i^2", "V_i = Gamma_i^2 Sa(T_i)", "combined by SRSS, or by CQC with rho_12",
                   "one mode: u = Sa/w^2, V = M Sa, M_base = V L"]}, [
    exp("joint_displacement", "RX", "A0", "UX", srss(u1m), "m"),
    exp("joint_displacement", "RX", "B0", "UX", srss(u2m), "m"),
    exp("joint_displacement", "RXC", "A0", "UX", cqc(u1m), "m"),
    exp("joint_displacement", "RXC", "B0", "UX", cqc(u2m), "m"),
    exp("joint_displacement", "RZ", "C1", "UZ", at_ / wt_**2, "m"),
    exp("joint_reaction", "RZ", "C0", "FZ", Mt_ * at_, "N"),
    exp("joint_reaction", "RZ", "C0", "MY", Mt_ * at_ * Lt_, "N*m"),
    exp("frame_station", "RZ", "CANT", "M3", Mt_ * at_ * Lt_, "N*m", 0.0),
], tol=MOD_TOL)

# ---------------------------------------------------------------- mass source
# Mass from load patterns: the downward load over standard gravity, at each joint.
GRAV = 9.80665
Lq1, W1, W2, f1, K2 = 3.0, 20_000.0, 4_000.0, 0.5, dict(SEC, name="B", i22=2e-4)
mq1 = (f1 * W1 + W2) / GRAV
Tq = {ax: 2 * math.pi * math.sqrt(mq1 / k_) for ax, k_ in {
    "Z": 3 * E * K2["i33"] / Lq1**3, "Y": 3 * E * K2["i22"] / Lq1**3, "X": E * K2["area"] / Lq1}.items()}
source1 = {"elements": False, "added_masses": False,
           "patterns": [{"pattern": "W1", "scale": f1}, {"pattern": "W2", "scale": 1.0}]}
cases1 = [{"type": "LinearStatic", "name": "S", "loads": [{"pattern": "W1", "scale": 1.0}]},
          {"type": "Modal", "name": "M", "modes": 3}]


def mass_model1(loads, title):
    return model(
        title,
        [J("A", 0, 0, 0, FIX), JM("B", Lq1, 0, 0, None, [999.0, 999.0, 999.0, 0, 0, 0])],
        [{"name": "F1", "i": "A", "j": "B", "section": "B"}], [K2], [{"name": "W1"}, {"name": "W2"}],
        joint_loads=loads,
        materials=[{"name": "STEEL", "e": E, "nu": NU, "unit_weight": 0.0, "mass_density": 7850.0}],
        cases=cases1, schema=7, mass_source=source1)


write("V-MASS-001", "Mass source: only patterns, leaving out density and added mass", ["F07-001", "F09-001"], mass_model1([
    {"pattern": "W1", "joint": "B", "values": [5000.0, 0, -W1, 0, 1000.0, 0]},
    {"pattern": "W2", "joint": "B", "values": [0, 0, -W2, 0, 0, 0]},
], "V-MASS-001 patterns only"), {
    "kind": "analytical", "source": "One mass on a massless cantilever: T = 2 pi sqrt(m/k), m = sum(f W)/g",
    "derivation": ["m = (0.5 x 20000 + 4000)/9.80665", "the horizontal force and the moment of the pattern give no mass",
                   "the density and the added mass of the model are left out by the source",
                   "k = 3 E I33/L^3 in Z, 3 E I22/L^3 in Y, E A/L in X",
                   "the static case still has the horizontal force: UX = F L/(E A)"]}, [
    exp("modal_period", "M", "1", "", Tq["Z"], "s"),
    exp("modal_period", "M", "2", "", Tq["Y"], "s"),
    exp("modal_period", "M", "3", "", Tq["X"], "s"),
    exp("modal_mass_ratio", "M", "1", "Z", 1.0, "1"),
    exp("modal_mass_ratio", "M", "2", "Y", 1.0, "1"),
    exp("modal_mass_ratio", "M", "3", "X", 1.0, "1"),
    exp("joint_displacement", "S", "B", "UX", 5000.0 * Lq1 / (E * K2["area"]), "m"),
], tol=MOD_TOL)

# In kip and inch: elements, added mass and a uniform load with self weight.
KIP, INCH = 4448.2216152605, 0.0254
Lq2, Eq2, Aq2, I3q2, I2q2 = 120.0, 29000.0, 10.0, 100.0, 200.0
gam2, rho2, add2, wq2, f2 = 0.00028, 7.3e-7, 0.02, 0.01, 0.7
L_si, E_si, A_si = Lq2 * INCH, Eq2 * KIP / INCH**2, Aq2 * INCH**2
I3_si, I2_si = I3q2 * INCH**4, I2q2 * INCH**4
m_elem = 0.5 * (rho2 * KIP / INCH**4) * A_si * L_si
m_add = add2 * KIP / INCH
m_load = f2 * 0.5 * (wq2 * KIP / INCH + (gam2 * KIP / INCH**3) * A_si) * L_si / GRAV
mq2 = m_elem + m_add + m_load
write("V-MASS-002", "Mass source in kip and inch: elements, added mass, and a uniform load with self weight", ["F07-001", "F09-001", "units"], model(
    "V-MASS-002 kip and inch",
    [J("A", 0, 0, 0, FIX), JM("B", Lq2, 0, 0, None, [add2, add2, add2, 0, 0, 0])],
    [{"name": "F1", "i": "A", "j": "B", "section": "B"}],
    [{"name": "B", "material": "STEEL", "area": Aq2, "i33": I3q2, "i22": I2q2, "j": 50.0}],
    [{"name": "D", "self_weight_multiplier": 1.0}],
    frame_loads=[{"pattern": "D", "frame": "F1", "load": {"kind": "Uniform", "direction": "Gravity", "value": wq2}}],
    materials=[{"name": "STEEL", "e": Eq2, "nu": NU, "unit_weight": gam2, "mass_density": rho2}],
    units={"force": "kip", "length": "in"},
    cases=[{"type": "Modal", "name": "M", "modes": 3}], schema=7,
    mass_source={"elements": True, "added_masses": True, "patterns": [{"pattern": "D", "scale": f2}]}),
    {"kind": "analytical", "source": "One mass on a cantilever, in SI: half of the bar's mass and half of its load reach the free joint",
     "derivation": ["m = rho A L/2 + m_added + f (w + gamma A) L/(2 g), with g = 9.80665 m/s2 in SI",
                    "the load is uniform, so each end takes half", "T = 2 pi sqrt(m/k)"]}, [
    exp("modal_period", "M", "1", "", 2 * math.pi * math.sqrt(mq2 * L_si**3 / (3 * E_si * I3_si)), "s"),
    exp("modal_period", "M", "2", "", 2 * math.pi * math.sqrt(mq2 * L_si**3 / (3 * E_si * I2_si)), "s"),
    exp("modal_period", "M", "3", "", 2 * math.pi * math.sqrt(mq2 * L_si / (E_si * A_si)), "s"),
], tol=MOD_TOL)

# A slab on four springs: the area load, and a spectrum on the mass it gives.
qq3, ax3, ay3, kq3, sa3 = 5000.0, 4.0, 3.0, 1.0e6, 1.5
mq3 = qq3 * ax3 * ay3 / 4 / GRAV
wq3 = math.sqrt(kq3 / mq3)
RUZ = [True, True, False, True, True, True]
jq3 = [JS(n_, x_, y_, 0, RUZ, [0, 0, kq3, 0, 0, 0]) for n_, x_, y_ in
       [("A", 0, 0), ("B", ax3, 0), ("C", ax3, ay3), ("D", 0, ay3)]]
write("V-MASS-003", "Mass source: area load on a slab on springs, with a spectrum", ["F07-001", "F09-001", "F10-001"], model(
    "V-MASS-003 slab on springs",
    jq3, [], [], [{"name": "Q"}],
    materials=[{"name": "M", "e": E, "nu": NU, "unit_weight": 0.0}],
    area_sections=[dict(name="SH", material="M", thickness=0.2)],
    areas=[{"name": "S1", "section": "SH", "joints": ["A", "B", "C", "D"]}],
    area_loads=[{"pattern": "Q", "area": "S1", "direction": "Gravity", "value": qq3}],
    spectra=[{"name": "F", "points": [[0.0, sa3], [100.0, sa3]]}],
    cases=[{"type": "Modal", "name": "M", "modes": 1},
           {"type": "ResponseSpectrum", "name": "RZ", "modal_case": "M", "function": "F", "direction": "Z", "scale": GRAV}],
    schema=7, mass_source={"elements": False, "added_masses": False, "patterns": [{"pattern": "Q", "scale": 1.0}]}),
    {"kind": "analytical", "source": "One rigid mode on equal springs, with a quarter of the load at each joint",
     "derivation": ["m = q A/(4 g) per joint", "T = 2 pi sqrt(m/k)", "u = Sa/w^2 for a flat spectrum: Sa = 1.5 g"]}, [
    exp("modal_period", "M", "1", "", 2 * math.pi / wq3, "s"),
    exp("modal_mass_ratio", "M", "1", "Z", 1.0, "1"),
    exp("joint_displacement", "RZ", "A", "UZ", sa3 * GRAV / wq3**2, "m"),
    exp("joint_displacement", "RZ", "C", "UZ", sa3 * GRAV / wq3**2, "m"),
], tol=MOD_TOL)

write("V-MASS-004", "Mass source: an upward load is negative mass, so the modes are refused and the static case runs", ["F07-001"], mass_model1([
    {"pattern": "W1", "joint": "B", "values": [0, 0, W1, 0, 0, 0]},
], "V-MASS-004 upward load"), {"kind": "analytical", "source": "Negative mass has no meaning: the case must end in error and say why",
    "derivation": ["the static case is independent of the source: UZ = P L^3/(3 E I33)"]}, [
    exp("joint_displacement", "S", "B", "UZ", W1 * Lq1**3 / (3 * E * K2["i33"]), "m"),
], expected_status=[{"case": "M", "completion": "error", "physical_status": "indeterminate", "message_contains": "negative mass"}], tol=MOD_TOL)

# ---------------------------------------------------------------- auto seismic
# Lateral load from a coefficient: V = C W, W = g sum(m) over the joints free in
# the load direction, F_i = V m_i h_i^k / sum(m h^k), h from the lowest joint
# (decision 0024; W corrected by decision 0044 against a real file, where the
# generated forces count only free joints). A cantilever column with lumped masses
# is statically determinate, so the forces show in the reactions and in the
# deflections of a cantilever under point loads.
EI_c = dict(SEC, name="C", as2=0.0, as3=0.0)
hs = [0.0, 3.0, 6.0, 10.0]
ms = [700.0, 2000.0, 1500.0, 1000.0]   # the base is restrained: its mass is not in W


def seismic_forces(masses, heights, c, k, free=None):
    low = min(heights)
    free = free if free is not None else [h_ > low for h_ in heights]
    w = GRAV * sum(m_ for m_, f_ in zip(masses, free) if f_)
    share = [m_ * (h_ - low)**k if h_ > low else 0.0 for m_, h_ in zip(masses, heights)]
    return [c * w * s_ / sum(share) for s_ in share]


def cantilever_deflection(forces, heights, z, ei):
    """Point loads on a cantilever fixed at z = 0, deflection at height z."""
    out = 0.0
    for p_, a_ in zip(forces, heights):
        if p_:
            out += p_ * z**2 * (3 * a_ - z) / (6 * ei) if z <= a_ else p_ * a_**2 * (3 * z - a_) / (6 * ei)
    return out


fx1 = seismic_forces(ms, hs, 0.1, 1.0)
fy1 = seismic_forces(ms, hs, 0.2, 2.0)
ei1 = E * EI_c["i33"]
write("V-SEIS-001", "Auto seismic load on a column with lumped masses, linear and quadratic with height", ["F06-010", "F07-001"], model(
    "V-SEIS-001 seismic coefficient",
    [JM(f"N{k_}", 0, 0, h_, FIX if k_ == 0 else None, [m_, m_, m_, 0, 0, 0]) for k_, (h_, m_) in enumerate(zip(hs, ms))],
    [{"name": f"C{k_}", "i": f"N{k_}", "j": f"N{k_ + 1}", "section": "C"} for k_ in range(3)],
    [EI_c],
    [{"name": "EX", "auto_seismic": {"direction": "X", "coefficient": 0.1, "exponent": 1.0}},
     {"name": "EY", "auto_seismic": {"direction": "Y", "coefficient": 0.2, "exponent": 2.0}}],
    cases=[{"type": "LinearStatic", "name": "SX", "loads": [{"pattern": "EX", "scale": 1.0}]},
           {"type": "LinearStatic", "name": "SY", "loads": [{"pattern": "EY", "scale": 1.5}]}],
    schema=8,
), {"kind": "analytical", "source": "Coefficient method on lumped masses; Euler-Bernoulli cantilever under point loads",
    "derivation": ["W = g sum(m) over joints free in the load direction: the restrained base is out (decision 0044); V = C W",
                   "F_i = V m_i h_i^k / sum(m h^k), h from the lowest joint, so the base takes no force",
                   "base reaction: FX = -V, MY = -sum(F h); in Y: FY = -V, MX = +sum(F h)",
                   "deflection at z of a load P at a: P z^2 (3a - z)/(6EI) below it, P a^2 (3z - a)/(6EI) above it"]}, [
    exp("joint_reaction", "SX", "N0", "FX", -sum(fx1), "N"),
    exp("joint_reaction", "SX", "N0", "MY", -sum(f_ * h_ for f_, h_ in zip(fx1, hs)), "N*m"),
    exp("joint_reaction", "SY", "N0", "FY", -1.5 * sum(fy1), "N"),
    exp("joint_reaction", "SY", "N0", "MX", 1.5 * sum(f_ * h_ for f_, h_ in zip(fy1, hs)), "N*m"),
    *[exp("joint_displacement", "SX", f"N{k_}", "UX", cantilever_deflection(fx1, hs, hs[k_], ei1), "m") for k_ in (1, 2, 3)],
    *[exp("joint_displacement", "SY", f"N{k_}", "UY", 1.5 * cantilever_deflection(fy1, hs, hs[k_], ei1), "m") for k_ in (1, 2, 3)],
])

# The mass from a mass source with a load pattern, and its share at both ends of
# a loaded arm: the arm takes half its load at its tip, which is also loaded.
Hc, La, Pd, wd = 4.0, 2.0, 30_000.0, 6_000.0
m_top = (Pd + wd * La / 2) / GRAV
m_tip = (wd * La / 2) / GRAV
_, f_top, f_tip = seismic_forces([0.0, m_top, m_tip], [0.0, Hc, Hc], 0.15, 1.5)
V2 = f_top + f_tip
write("V-SEIS-002", "Auto seismic load on the mass of a mass source, with gravity in the same case", ["F06-010", "F07-001"], model(
    "V-SEIS-002 mass from loads",
    [J("A", 0, 0, 0, FIX), J("B", 0, 0, Hc), J("T", La, 0, Hc)],
    [{"name": "COL", "i": "A", "j": "B", "section": "C"}, {"name": "ARM", "i": "B", "j": "T", "section": "C"}],
    [EI_c], [{"name": "D"}, {"name": "EX", "auto_seismic": {"direction": "X", "coefficient": 0.15, "exponent": 1.5}}],
    joint_loads=[{"pattern": "D", "joint": "B", "values": [0, 0, -Pd, 0, 0, 0]}],
    frame_loads=[{"pattern": "D", "frame": "ARM", "load": {"kind": "Uniform", "direction": "Gravity", "value": wd}}],
    materials=[{"name": "STEEL", "e": E, "nu": NU, "unit_weight": 0.0, "mass_density": 7850.0}],
    cases=[{"type": "LinearStatic", "name": "S", "loads": [{"pattern": "D", "scale": 1.0}, {"pattern": "EX", "scale": 1.0}]}],
    schema=8, mass_source={"elements": False, "added_masses": False, "patterns": [{"pattern": "D", "scale": 1.0}]},
), {"kind": "analytical", "source": "Coefficient method on the mass of the load pattern D; the column is a cantilever",
    "derivation": ["m = downward load / g at each joint: the arm load splits in halves, the column top adds P",
                   "both joints at the same height: F = V m / sum(m), whatever k",
                   "reactions: FX = -V, FZ = P + w L",
                   "UX at the top = V H^3/(3 EI) + M H^2/(2 EI), M = w L^2/2 from the arm; the arm takes its force axially"]}, [
    exp("joint_reaction", "S", "A", "FX", -V2, "N"),
    exp("joint_reaction", "S", "A", "FZ", Pd + wd * La, "N"),
    exp("joint_displacement", "S", "B", "UX",
        V2 * Hc**3 / (3 * E * EI_c["i33"]) + wd * La**2 / 2 * Hc**2 / (2 * E * EI_c["i33"]), "m"),
])

# With no mass above the base there is no lateral load: the case says so, and
# the other cases still run.
write("V-SEIS-003", "Auto seismic load with no mass above the base: an error that says why", ["F06-010"], model(
    "V-SEIS-003 no mass",
    [JM("A", 0, 0, 0, FIX, [500.0, 500.0, 500.0, 0, 0, 0]), J("B", 0, 0, Hc)],
    [{"name": "COL", "i": "A", "j": "B", "section": "C"}],
    [EI_c], [{"name": "P"}, {"name": "EX", "auto_seismic": {"direction": "X", "coefficient": 0.1, "exponent": 1.0}}],
    joint_loads=[{"pattern": "P", "joint": "B", "values": [1000.0, 0, 0, 0, 0, 0]}],
    cases=[{"type": "LinearStatic", "name": "SX", "loads": [{"pattern": "EX", "scale": 1.0}]},
           {"type": "LinearStatic", "name": "S", "loads": [{"pattern": "P", "scale": 1.0}]}],
    schema=8,
), {"kind": "analytical", "source": "The only mass is at the base, where h = 0: sum(m h^k) = 0 and the load is undefined",
    "derivation": ["the other case is a cantilever: UX = P H^3/(3 EI)"]}, [
    exp("joint_displacement", "S", "B", "UX", 1000.0 * Hc**3 / (3 * E * EI_c["i33"]), "m"),
], expected_status=[{"case": "SX", "completion": "error", "physical_status": "indeterminate", "message_contains": "no mass along X"}])

# ---------------------------------------------------------------- P-Delta
Lp, Hp, Pp = 5.0, 1000.0, 500_000.0
EI_p = E * I
kp = math.sqrt(Pp / EI_p)
w_pd = Hp / (Pp * kp) * (math.tan(kp * Lp) - kp * Lp)
rot_pd = Hp / Pp * (1.0 / math.cos(kp * Lp) - 1.0)
M0_pd = Hp * math.tan(kp * Lp) / kp
w_lin = Hp * Lp**3 / (3 * EI_p)
rot_lin = Hp * Lp**2 / (2 * EI_p)
uz_ax = -Pp * Lp / (E * SEC["area"])
write("V-PD-001", "P-Delta cantilever column: axial compression plus lateral load against the beam-column solution", ["F08-005", "F08-001", "F18"], model(
    "V-PD-001 P-Delta cantilever",
    [J("A", 0, 0, 0, FIX), J("T", 0, 0, Lp)],
    [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 32}}],
    [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "T", "values": [Hp, 0.0, -Pp, 0.0, 0.0, 0.0]}],
    cases=[
        {"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "L", "scale": 1.0}]},
        {"type": "NonlinearStatic", "name": "PD", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "PDelta"},
    ],
    schema=9,
), {"kind": "analytical", "source": "Beam-column with constant axial compression and a tip lateral load (Euler-Bernoulli, no shear), exact stability functions",
    "derivation": ["EI w'''' + P w'' = 0, k^2 = P/(EI)",
                   "tip deflection H (tan(kL) - kL)/(P k), tip rotation H (sec(kL) - 1)/P",
                   "base moment -H tan(kL)/k = -(H L + P w(L)); reactions FX = -H, FZ = P",
                   "linear case: H L^3/(3 EI), H L^2/(2 EI), axial shortening -P L/(E A)"]}, [
    exp("joint_displacement", "LIN", "T", "UX", w_lin, "m"),
    exp("joint_displacement", "LIN", "T", "UZ", uz_ax, "m"),
    exp("joint_displacement", "LIN", "T", "RY", rot_lin, "rad"),
    exp("joint_reaction", "LIN", "A", "FX", -Hp, "N"),
    exp("joint_reaction", "LIN", "A", "FZ", Pp, "N"),
    exp("joint_reaction", "LIN", "A", "MY", -Hp * Lp, "N*m"),
    exp("joint_displacement", "PD", "T", "UX", w_pd, "m"),
    exp("joint_displacement", "PD", "T", "UZ", uz_ax, "m"),
    exp("joint_displacement", "PD", "T", "RY", rot_pd, "rad"),
    exp("joint_reaction", "PD", "A", "FX", -Hp, "N"),
    exp("joint_reaction", "PD", "A", "FZ", Pp, "N"),
    exp("joint_reaction", "PD", "A", "MY", -M0_pd, "N*m"),
])

Pcr_p = math.pi**2 * EI_p / (4 * Lp**2)
P_over = 1.5 * Pcr_p
write("V-PD-002", "P-Delta beyond the Euler load: the geometric stiffness loses positive definiteness", ["F08-005"], model(
    "V-PD-002 P-Delta buckling limit",
    [J("A", 0, 0, 0, FIX), J("T", 0, 0, Lp)],
    [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 16}}],
    [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "T", "values": [0.0, 0.0, -P_over, 0.0, 0.0, 0.0]}],
    cases=[
        {"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "L", "scale": 1.0}]},
        {"type": "NonlinearStatic", "name": "PD", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "PDelta"},
    ],
    schema=9,
), {"kind": "analytical", "source": "Euler buckling load of a fixed-free column P_cr = pi^2 EI/(4 L^2); a load above it makes the tangent stiffness indefinite",
    "derivation": ["P = 1.5 P_cr > P_cr: the P-Delta stiffness K_e + K_g is not positive definite",
                   "the linear case still solves: UZ = -P L/(E A)"]}, [
    exp("joint_displacement", "LIN", "T", "UZ", -P_over * Lp / (E * SEC["area"]), "m"),
], expected_status=[{"case": "PD", "completion": "partial", "physical_status": "physical_limit", "message_contains": "positive definite"}])

# ---------------------------------------------------------------- material nonlinearity (fiber sections)
Anl, Lnl, fynl, bnl = 1e-3, 2.0, 250e6, 0.01
a_nl = 0.02
fib_bar = [{"area": Anl / 4.0, "y": y, "z": z} for y in (-a_nl, a_nl) for z in (-a_nl, a_nl)]
Fy_nl = fynl * Anl
Pnl = 400_000.0
uy_nl = fynl / E * Lnl
kpost_nl = bnl * E * Anl / Lnl
u_nl = uy_nl + (Pnl - Fy_nl) / kpost_nl
u_lin_nl = Pnl * Lnl / (E * Anl)
write("V-NL-001", "Bilinear uniaxial material in a fiber bar: elastic, yield and hardening against the closed form", ["F12-001", "F12-002"], model(
    "V-NL-001 bilinear fiber bar",
    [J("1", 0, 0, 0, FIX), J("2", Lnl, 0, 0)],
    [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "S", "j": 1e-6, "fibers": fib_bar}], [{"name": "L"}],
    materials=[{"name": "S", "e": E, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "Bilinear", "yield_stress": fynl, "hardening": bnl}}],
    joint_loads=[{"pattern": "L", "joint": "2", "values": [Pnl, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[
        {"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "L", "scale": 1.0}]},
        {"type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "L", "scale": 1.0}],
         "geometric": "None", "steps": 8, "max_iterations": 50, "tolerance": 1e-11},
    ],
    schema=10,
), {"kind": "analytical", "source": "Bilinear kinematic-hardening uniaxial bar under constant axial force, closed form",
    "derivation": ["yield strain ey = fy/E and yield force Fy = fy A",
                   "for P > Fy: u = ey L + (P - Fy)/(b E A / L)",
                   "linear case: u = P L/(E A)"]}, [
    exp("joint_displacement", "LIN", "2", "UX", u_lin_nl, "m"),
    exp("joint_reaction", "LIN", "1", "FX", -Pnl, "N"),
    exp("joint_displacement", "NL", "2", "UX", u_nl, "m"),
    exp("joint_reaction", "NL", "1", "FX", -Pnl, "N"),
])

depth_nl, width_nl, Lb = 0.3, 0.2, 2.0
ny_nl, nz_nl = 20, 4
dy_nl, dz_nl = depth_nl / ny_nl, width_nl / nz_nl
fib_bend = []
for iy in range(ny_nl):
    y = -depth_nl / 2 + (iy + 0.5) * dy_nl
    for iz in range(nz_nl):
        z = -width_nl / 2 + (iz + 0.5) * dz_nl
        fib_bend.append({"area": dy_nl * dz_nl, "y": y, "z": z})
kappa_nl = 0.02


def stress_nl(eps):
    ey = fynl / E
    if abs(eps) <= ey:
        return E * eps
    return math.copysign(fynl + bnl * E * (abs(eps) - ey), eps)


M3_nl = sum(-f["y"] * stress_nl(-f["y"] * kappa_nl) * f["area"] for f in fib_bend)
I33_nl = sum(f["area"] * f["y"] ** 2 for f in fib_bend)
kappa_lin_nl = M3_nl / (E * I33_nl)
uz_nl = kappa_nl * Lb**2 / 2
ry_nl = -kappa_nl * Lb
write("V-NL-002", "Fiber section under a constant end moment: distributed plasticity against the fiber sum", ["F12-001", "F12-002"], model(
    "V-NL-002 fiber cantilever pure bending",
    [J("1", 0, 0, 0, FIX), J("2", Lb, 0, 0)],
    [{"name": "BEAM", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "S", "j": 1e-4, "fibers": fib_bend}], [{"name": "L"}],
    materials=[{"name": "S", "e": E, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "Bilinear", "yield_stress": fynl, "hardening": bnl}}],
    joint_loads=[{"pattern": "L", "joint": "2", "values": [0.0, 0.0, 0.0, 0.0, -M3_nl, 0.0]}],
    cases=[
        {"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "L", "scale": 1.0}]},
        {"type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "L", "scale": 1.0}],
         "geometric": "None", "steps": 10, "max_iterations": 50, "tolerance": 1e-11},
    ],
    schema=10,
), {"kind": "analytical", "source": "Fiber section under constant end moment: independent fiber sum in tools/gen_cases.py, constant curvature Euler-Bernoulli",
    "derivation": ["fiber strain eps = -y kappa3; bilinear stress from fy, E, b",
                   "M3 = sum(-y sigma A); a cantilever under a constant moment has constant curvature",
                   "tip UZ = kappa L^2/2 and RY = -kappa L; linear case kappa = M3/(E I33)"]}, [
    exp("joint_displacement", "LIN", "2", "UZ", kappa_lin_nl * Lb**2 / 2, "m"),
    exp("joint_displacement", "LIN", "2", "RY", -kappa_lin_nl * Lb, "rad"),
    exp("joint_reaction", "LIN", "1", "MY", M3_nl, "N*m"),
    exp("joint_displacement", "NL", "2", "UZ", uz_nl, "m"),
    exp("joint_displacement", "NL", "2", "RY", ry_nl, "rad"),
    exp("joint_reaction", "NL", "1", "MY", M3_nl, "N*m"),
])

# ---------------------------------------------------------------- tension/compression-only bars (decision 0031)
Atc, Ltc, Ptc = 0.01, 2.0, 100_000.0
utc = Ptc * Ltc / (2 * E * Atc)
write("V-TC-001", "Tension-only and compression-only bars in parallel: active-set iteration against the closed form", ["F04-009"], model(
    "V-TC-001 tension/compression-only bars",
    [J("A", 0, 0, 0, FIX), J("B", Ltc, 0, 0)],
    [{"name": "E", "i": "A", "j": "B", "section": "B"},
     {"name": "T", "i": "A", "j": "B", "section": "B", "tension_only": True},
     {"name": "C", "i": "A", "j": "B", "section": "B", "compression_only": True}],
    [SEC], [{"name": "TENS"}, {"name": "COMP"}],
    joint_loads=[{"pattern": "TENS", "joint": "B", "values": [Ptc, 0.0, 0.0, 0.0, 0.0, 0.0]},
                 {"pattern": "COMP", "joint": "B", "values": [-Ptc, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[
        {"type": "NonlinearStatic", "name": "T", "loads": [{"pattern": "TENS", "scale": 1.0}], "geometric": "None"},
        {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "COMP", "scale": 1.0}], "geometric": "None"},
    ],
    schema=11,
), {"kind": "analytical", "source": "Parallel axial bars with the same EA/L: the tension-only and compression-only bars switch off in the forbidden sign, closed form",
    "derivation": ["EA/L = E A / L; under tension the elastic and tension-only bars share P: u = P/(2 EA/L), N = P/2 each; the compression-only bar is slack",
                   "under compression the elastic and compression-only bars share P: u = -P/(2 EA/L), N = -P/2 each; the tension-only bar is slack"]}, [
    exp("joint_displacement", "T", "B", "UX", utc, "m"),
    exp("joint_reaction", "T", "A", "FX", -Ptc, "N"),
    exp("frame_station", "T", "E", "P", Ptc / 2, "N", 0.5),
    exp("frame_station", "T", "T", "P", Ptc / 2, "N", 0.5),
    exp("frame_station", "T", "C", "P", 0.0, "N", 0.5),
    exp("joint_displacement", "C", "B", "UX", -utc, "m"),
    exp("joint_reaction", "C", "A", "FX", Ptc, "N"),
    exp("frame_station", "C", "E", "P", -Ptc / 2, "N", 0.5),
    exp("frame_station", "C", "T", "P", 0.0, "N", 0.5),
    exp("frame_station", "C", "C", "P", -Ptc / 2, "N", 0.5),
])

# ---------------------------------------------------------------- OOFEM isoasymm1d asymmetric elastic (decision 0032)
Ect, Ett, mat_m = 10e9, 30e9, 15.0
Amat, Lmat = 0.01, 2.0
a_mat = 0.02
fib_mat = [{"area": Amat / 4.0, "y": y, "z": z} for y in (-a_mat, a_mat) for z in (-a_mat, a_mat)]


def stress_isoasymm1d(eps, ec=Ect, et=Ett, m=mat_m):
    x = m * eps
    ax = abs(x)
    log_cosh = ax + math.log(0.5 * (1.0 + math.exp(-2.0 * ax)))
    return 0.5 * (et - ec) * (log_cosh / m) + eps * 0.5 * (ec + et)


def strain_for_stress(target):
    lo, hi = -1.0, 1.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if stress_isoasymm1d(mid) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


Pmat = 100_000.0
eps_t_mat = strain_for_stress(Pmat / Amat)
eps_c_mat = strain_for_stress(-Pmat / Amat)
write("V-MAT-001", "OOFEM isoasymm1d asymmetric elastic material in a fiber bar: tension and compression against the closed-form law", ["F12-001"], model(
    "V-MAT-001 OOFEM asymmetric elastic bar",
    [J("1", 0, 0, 0, FIX), J("2", Lmat, 0, 0)],
    [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "S", "j": 1e-6, "fibers": fib_mat}], [{"name": "TENS"}, {"name": "COMP"}],
    materials=[{"name": "S", "e": Ect, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "AsymmetricElastic", "tension_modulus": Ett, "smoothing": mat_m}}],
    joint_loads=[{"pattern": "TENS", "joint": "2", "values": [Pmat, 0.0, 0.0, 0.0, 0.0, 0.0]},
                 {"pattern": "COMP", "joint": "2", "values": [-Pmat, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[
        {"type": "NonlinearStatic", "name": "T", "loads": [{"pattern": "TENS", "scale": 1.0}],
         "geometric": "None", "steps": 5, "max_iterations": 50, "tolerance": 1e-11},
        {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "COMP", "scale": 1.0}],
         "geometric": "None", "steps": 5, "max_iterations": 50, "tolerance": 1e-11},
    ],
    schema=11,
), {"kind": "analytical", "source": "OOFEM IsotropicAsymmetric1DMaterial (isoasymm1d) formula: stress = 0.5(Et-Ec) ln(cosh(m eps))/m + 0.5(Ec+Et) eps; strain by bisection in tools/gen_cases.py",
    "derivation": ["uniform axial strain in the fiber bar: u = eps L, reaction = -P",
                   "tension and compression use the same smooth asymmetric law; moduli Ec=10 GPa, Et=30 GPa, m=15"]}, [
    exp("joint_displacement", "T", "2", "UX", eps_t_mat * Lmat, "m"),
    exp("joint_reaction", "T", "1", "FX", -Pmat, "N"),
    exp("joint_displacement", "C", "2", "UX", eps_c_mat * Lmat, "m"),
    exp("joint_reaction", "C", "1", "FX", Pmat, "N"),
])

# ---------------------------------------------------------------- concrete and Mazars damage (decision 0049)
Econ, nuc, fc, epsc0, fcu, epscu, lamc, ftc, Ets = 30e9, 0.2, 30e6, 0.002, 5e6, 0.01, 0.1, 3e6, 30e9
Lc, Ac = 2.0, 0.01
a_conc = 0.02
fib_conc = [{"area": Ac / 4.0, "y": y, "z": z} for y in (-a_conc, a_conc) for z in (-a_conc, a_conc)]
eps_conc_c, eps_conc_t = -0.006, 0.00015
sig_conc_c = -fc + (fc - fcu) * ((-eps_conc_c) - epsc0) / (epscu - epsc0)
sig_conc_t = ftc - Ets * (eps_conc_t - ftc / Econ)
N_conc_c, N_conc_t = sig_conc_c * Ac, sig_conc_t * Ac
write("V-CONC-001", "Concrete uniaxial law in a fiber bar: compression softening and tension softening under displacement control",
      ["F12-001"], model(
    "V-CONC-001 concrete fiber bar",
    [J("1", 0, 0, 0, FIX), J("2", Lc, 0, 0, [False, True, True, True, True, True])],
    [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "C", "j": 1e-6, "fibers": fib_conc}], [{"name": "COMP"}, {"name": "TENS"}],
    materials=[{"name": "C", "e": Econ, "nu": nuc, "unit_weight": 0.0,
                "nonlinear": {"kind": "Concrete", "compressive_strength": fc, "peak_strain": epsc0,
                              "residual_strength": fcu, "ultimate_strain": epscu,
                              "unloading_slope_ratio": lamc, "tensile_strength": ftc,
                              "tension_softening_modulus": Ets}}],
    joint_loads=[{"pattern": "COMP", "joint": "2", "values": [N_conc_c, 0.0, 0.0, 0.0, 0.0, 0.0]},
                 {"pattern": "TENS", "joint": "2", "values": [N_conc_t, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[
        {"type": "NonlinearStatic", "name": "COMP", "loads": [{"pattern": "COMP", "scale": 1.0}],
         "geometric": "None", "steps": 6, "max_iterations": 50, "tolerance": 1e-11,
         "control": {"type": "Displacement", "joint": "2", "component": "UX", "target": eps_conc_c * Lc}},
        {"type": "NonlinearStatic", "name": "TENS", "loads": [{"pattern": "TENS", "scale": 1.0}],
         "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11,
         "control": {"type": "Displacement", "joint": "2", "component": "UX", "target": eps_conc_t * Lc}},
    ],
    schema=19,
), {"kind": "analytical",
    "source": "Uniaxial concrete envelope in tools/gen_cases.py: parabolic compression, linear softening to residual strength, linear tension softening",
    "derivation": [
        f"E0 = 2 fc/epsc0 = {2*fc/epsc0:.12g} Pa; compression at eps = {eps_conc_c}: sigma = -fc + (fc - fcu)(|eps| - epsc0)/(epscu - epsc0) = {sig_conc_c:.12g} Pa",
        f"tension peak strain ft/E0 = {ftc/Econ:.12g}; at eps = {eps_conc_t}: sigma = ft - Ets (eps - ft/E0) = {sig_conc_t:.12g} Pa",
        f"uniform fiber bar: u = eps L (compression {eps_conc_c*Lc:.12g} m, tension {eps_conc_t*Lc:.12g} m); N = sigma A = {N_conc_c:.12g} N and {N_conc_t:.12g} N",
        "load factor is 1 because each reference pattern is the equilibrium nodal force; reactions are -N; the controlled path crosses the compression peak into the softening branch",
    ]}, [
    exp("joint_displacement", "COMP", "2", "UX", eps_conc_c * Lc, "m"),
    exp("nonlinear_load_factor", "COMP", "", "", 1.0, "1"),
    exp("nonlinear_controlled_displacement", "COMP", "", "", eps_conc_c * Lc, "m"),
    exp("joint_reaction", "COMP", "1", "FX", -N_conc_c, "N"),
    exp("frame_station", "COMP", "BAR", "P", N_conc_c, "N", 0.5),
    exp("joint_displacement", "TENS", "2", "UX", eps_conc_t * Lc, "m"),
    exp("nonlinear_load_factor", "TENS", "", "", 1.0, "1"),
    exp("nonlinear_controlled_displacement", "TENS", "", "", eps_conc_t * Lc, "m"),
    exp("joint_reaction", "TENS", "1", "FX", -N_conc_t, "N"),
    exp("frame_station", "TENS", "BAR", "P", N_conc_t, "N", 0.5),
])

Ema, numa, e0m, atm, btm, acm, bcm = 30e9, 0.2, 1e-4, 0.8, 2000.0, 0.8, 1000.0
eps_ma_t, eps_ma_c = 4e-4, -0.001
kap_ma_t = eps_ma_t
kap_ma_c = math.sqrt(2.0) * numa * (-eps_ma_c)
d_ma_t = 1.0 - (1.0 - atm) * e0m / kap_ma_t - atm * math.exp(-btm * (kap_ma_t - e0m))
d_ma_c = 1.0 - (1.0 - acm) * e0m / kap_ma_c - acm * math.exp(-bcm * (kap_ma_c - e0m))
sig_ma_t, sig_ma_c = (1.0 - d_ma_t) * Ema * eps_ma_t, (1.0 - d_ma_c) * Ema * eps_ma_c
N_ma_t, N_ma_c = sig_ma_t * Ac, sig_ma_c * Ac
write("V-MAZ-001", "Mazars scalar damage law in a fiber bar: tension and compression damage under displacement control",
      ["F12-001"], model(
    "V-MAZ-001 Mazars damage fiber bar",
    [J("1", 0, 0, 0, FIX), J("2", Lc, 0, 0, [False, True, True, True, True, True])],
    [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "M", "j": 1e-6, "fibers": fib_conc}], [{"name": "TENS"}, {"name": "COMP"}],
    materials=[{"name": "M", "e": Ema, "nu": numa, "unit_weight": 0.0,
                "nonlinear": {"kind": "Mazars", "threshold_strain": e0m,
                              "tensile_parameter": atm, "tensile_rate": btm,
                              "compressive_parameter": acm, "compressive_rate": bcm}}],
    joint_loads=[{"pattern": "TENS", "joint": "2", "values": [N_ma_t, 0.0, 0.0, 0.0, 0.0, 0.0]},
                 {"pattern": "COMP", "joint": "2", "values": [N_ma_c, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[
        {"type": "NonlinearStatic", "name": "TENS", "loads": [{"pattern": "TENS", "scale": 1.0}],
         "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11,
         "control": {"type": "Displacement", "joint": "2", "component": "UX", "target": eps_ma_t * Lc}},
        {"type": "NonlinearStatic", "name": "COMP", "loads": [{"pattern": "COMP", "scale": 1.0}],
         "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11,
         "control": {"type": "Displacement", "joint": "2", "component": "UX", "target": eps_ma_c * Lc}},
    ],
    schema=19,
), {"kind": "analytical",
    "source": "OOFEM MazarsMaterial uniaxial reduction in tools/gen_cases.py: kappa = eps in tension and kappa = sqrt(2) nu |eps| in compression, gt/gc power-law damage from MazarsMaterial::computeGt/computeGc, sigma = (1-omega) E eps",
    "derivation": [
        f"threshold e0 = {e0m}; tension eps = {eps_ma_t}: kappa = {kap_ma_t:.12g}, damage = {d_ma_t:.12g}, sigma = {sig_ma_t:.12g} Pa",
        f"compression eps = {eps_ma_c}: lateral Poisson strain gives kappa = sqrt(2) nu |eps| = {kap_ma_c:.12g}, damage = {d_ma_c:.12g}, sigma = {sig_ma_c:.12g} Pa",
        "secant stiffness (1-damage) E; uniform fiber bar u = eps L, N = sigma A, reference pattern equals N so the load factor is 1",
        "reactions are -N; damage grows monotonically and is committed only when a displacement step converges",
    ]}, [
    exp("joint_displacement", "TENS", "2", "UX", eps_ma_t * Lc, "m"),
    exp("nonlinear_load_factor", "TENS", "", "", 1.0, "1"),
    exp("nonlinear_controlled_displacement", "TENS", "", "", eps_ma_t * Lc, "m"),
    exp("joint_reaction", "TENS", "1", "FX", -N_ma_t, "N"),
    exp("frame_station", "TENS", "BAR", "P", N_ma_t, "N", 0.5),
    exp("joint_displacement", "COMP", "2", "UX", eps_ma_c * Lc, "m"),
    exp("nonlinear_load_factor", "COMP", "", "", 1.0, "1"),
    exp("nonlinear_controlled_displacement", "COMP", "", "", eps_ma_c * Lc, "m"),
    exp("joint_reaction", "COMP", "1", "FX", -N_ma_c, "N"),
    exp("frame_station", "COMP", "BAR", "P", N_ma_c, "N", 0.5),
])

# ---------------------------------------------------------------- zero I22 and J section (2D frame)
Lz0, Pz0 = 4.0, 10_000.0
Z2D = {"name": "B", "material": "STEEL", "area": 0.01, "i33": 1e-4, "i22": 0.0, "j": 0.0}
write("V-ZERO-001", "Section with zero I22 and J in a 2D frame: out-of-plane DOFs restrained, in-plane cantilever response", ["F02-001"], model(
    "V-ZERO-001 zero I22 and J",
    [J("A", 0, 0, 0, FIX), J("B", Lz0, 0, 0, [False, True, False, True, False, True])],
    [{"name": "BEAM", "i": "A", "j": "B", "section": "B"}],
    [Z2D], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "B", "values": [0.0, 0.0, -Pz0, 0.0, 0.0, 0.0]}],
    schema=11,
), {"kind": "analytical", "source": "Euler-Bernoulli cantilever in the 1-2 plane with I22 = J = 0 and out-of-plane DOFs restrained",
    "derivation": ["I22 and J only affect out-of-plane bending and torsion, both restrained",
                   "UZ = -P L^3/(3 E I33), RY = P L^2/(2 E I33), base FZ = P, MY = -P L"]}, [
    exp("joint_displacement", "LC1", "B", "UZ", -Pz0 * Lz0**3 / (3 * E * Z2D["i33"]), "m"),
    exp("joint_displacement", "LC1", "B", "RY", Pz0 * Lz0**2 / (2 * E * Z2D["i33"]), "rad"),
    exp("joint_reaction", "LC1", "A", "FZ", Pz0, "N"),
    exp("joint_reaction", "LC1", "A", "MY", -Pz0 * Lz0, "N*m"),
])

# ------------------------------------------------------- V-PLANE-001 (0040)
# A 2 x 1 strip of plane stress pulled on the edge x = 2 (decision 0040). The
# restraints are exactly what u = (p/E) x and v = -(nu p/E) y need, and that
# field is bilinear, so the element reproduces it to round-off: the tolerance
# is the closed-form one, not that of a mesh.
PL_P, PL_T = 1e6, 0.1
pl_e = PL_P / E                                   # 5e-6, the strain of the strip
pl_force = PL_P * PL_T / 2.0                      # 50000 N: the traction, in halves
write("V-PLANE-001", "Plane strip in uniaxial tension: the exact constant strain",
      ["F03-005", "F06-002"], model(
    "V-PLANE-001 plane strip",
    [J("A", 0, 0, 0, [True, True, False, False, False, False]),
     J("B", 2, 0, 0, [False, True, False, False, False, False]),
     J("C", 2, 1, 0),
     J("D", 0, 1, 0, [True, False, False, False, False, False])],
    [], [SEC], [{"name": "T"}],
    joint_loads=[{"pattern": "T", "joint": n_, "values": [pl_force, 0.0, 0.0, 0.0, 0.0, 0.0]}
                 for n_ in ("B", "C")],
    schema=11,
    area_sections=[dict(name="P", material="STEEL", thickness=PL_T, behavior="Plane")],
    areas=[{"name": "Q", "section": "P", "joints": ["A", "B", "C", "D"]}],
), {"kind": "analytical",
    "source": "Uniaxial plane stress of a strip (Hooke): sigma_x = p, epsilon_x = p/E, epsilon_y = -nu p/E",
    "derivation": [
        "u = (p/E) x and v = -(nu p/E) y satisfy the four restraints and are bilinear, so they are the exact answer",
        "the traction p t of the edge x = 2 integrates to p t h/2 = 50000 N at B and at C",
        "the edge x = 0 carries -p t h, half of it at A and half at D; the edges y = 0 and y = 1 carry no traction",
        "F11 = p t = 1e5 N/m, F22 = F12 = 0 and no plate: a plane area reports stresses times its thickness",
        "external work = 0.5 (2 x 50000 N x 1e-5 m) = 0.5 J"], }, [
    exp("joint_displacement", "LC1", "A", "UX", 0.0, "m"),
    exp("joint_displacement", "LC1", "B", "UX", 2 * pl_e, "m"),
    exp("joint_displacement", "LC1", "C", "UX", 2 * pl_e, "m"),
    exp("joint_displacement", "LC1", "C", "UY", -NU * pl_e, "m"),
    exp("joint_displacement", "LC1", "D", "UY", -NU * pl_e, "m"),
    exp("joint_reaction", "LC1", "A", "FX", -pl_force, "N"),
    exp("joint_reaction", "LC1", "D", "FX", -pl_force, "N"),
    exp("joint_reaction", "LC1", "A", "FY", 0.0, "N"),
    exp("joint_reaction", "LC1", "B", "FY", 0.0, "N"),
    exp("area_center", "LC1", "Q", "F11", PL_P * PL_T, "N/m"),
    exp("area_center", "LC1", "Q", "F22", 0.0, "N/m"),
    exp("area_center", "LC1", "Q", "M11", 0.0, "N*m/m"),
    exp("external_work", "LC1", "", "", 0.5 * 2 * pl_force * 2 * pl_e, "J"),
], tol=CLOSED_AREA)

# ------------------------------------------------------- V-AXI-001 (0041)
# Thick-wall cylinder under the pressure of its bore (decision 0041). The
# section stands in the plane x = 0, so the joint's y is the radius of the
# revolution and z is the axis. The mesh is 24 elements across the wall: the
# exact u(r) = A r + B/r is not in the bilinear space, so the tolerance is
# that of the mesh. Only one joint is held in z, to pin the translation the
# free ends leave free; the exact field already has w = 0 on z = 0.
LA_A, LA_B, LA_H, LA_P, LA_N = 0.1, 0.2, 0.1, 1e8, 24


def lame_u(r):
    """Radial displacement of the Lame solution with sigma_z = 0 on the ends."""
    return LA_P * LA_A**2 / (E * (LA_B**2 - LA_A**2)) * ((1 - NU) * r + (1 + NU) * LA_B**2 / r)


def lame_sr(r):
    return LA_P * LA_A**2 / (LA_B**2 - LA_A**2) * (1 - LA_B**2 / r**2)


def lame_st(r):
    return LA_P * LA_A**2 / (LA_B**2 - LA_A**2) * (1 + LA_B**2 / r**2)


# w = epsilon_z z, constant through the thickness because epsilon_r +
# epsilon_theta is constant for u = A r + B/r.
LA_W = -2 * NU * LA_P * LA_A**2 / (E * (LA_B**2 - LA_A**2)) * LA_H
la_rs = [LA_A + (LA_B - LA_A) * i / LA_N for i in range(LA_N + 1)]
la_joints = [J(f"W{i}_{k}", 0.0, r, k * LA_H,
               [False, False, i == 0 and k == 0, False, False, False])
             for i, r in enumerate(la_rs) for k in range(2)]
# Counterclockwise in (r, z): inner-outer along z = 0, then back along z = h.
la_areas = [{"name": f"A{i}", "section": "AX",
             "joints": [f"W{i}_0", f"W{i + 1}_0", f"W{i + 1}_1", f"W{i}_1"]} for i in range(LA_N)]
# The bore carries p 2 pi a h outward, shared by the two nodes of its face:
# p pi a h each, radial (+y), in generalized coordinates (decision 0041).
la_q = LA_P * math.pi * LA_A * LA_H
write("V-AXI-001", "Thick-wall cylinder under the pressure of its bore: the Lamé solution",
      ["F03-005", "F06-002"], model(
    "V-AXI-001 Lame cylinder",
    la_joints, [], [SEC], [{"name": "P"}],
    joint_loads=[{"pattern": "P", "joint": n_, "values": [0.0, la_q, 0.0, 0.0, 0.0, 0.0]}
                 for n_ in ("W0_0", "W0_1")],
    schema=12,
    area_sections=[dict(name="AX", material="STEEL", thickness=LA_H, behavior="Axisymmetric")],
    areas=la_areas,
), {"kind": "analytical",
    "source": "Lamé's thick-wall cylinder with traction-free ends (Timoshenko and Goodier, Theory of Elasticity, chapter on plane strain and axisymmetric problems)",
    "derivation": [
        "sigma_r = p a^2/(b^2 - a^2) (1 - b^2/r^2) and sigma_theta = p a^2/(b^2 - a^2) (1 + b^2/r^2)",
        "u = r (sigma_theta - nu sigma_r)/E = p a^2/(E (b^2 - a^2)) ((1 - nu) r + (1 + nu) b^2/r)",
        "epsilon_r + epsilon_theta is constant, so sigma_z = 0 holds with epsilon_z = -2 nu p a^2/(E (b^2 - a^2)) and w = epsilon_z z: the ends carry no traction and the pinned joint takes nothing",
        "the bore load is p 2 pi a h, half of it at each node of that face, radial",
        f"mesh: {LA_N} elements across the wall, so 1 % is the error of the mesh"], }, [
    exp("joint_displacement", "LC1", "W0_0", "UY", lame_u(LA_A), "m"),
    exp("joint_displacement", "LC1", "W0_1", "UY", lame_u(LA_A), "m"),
    exp("joint_displacement", "LC1", f"W{LA_N // 2}_0", "UY", lame_u(la_rs[LA_N // 2]), "m"),
    exp("joint_displacement", "LC1", f"W{LA_N}_0", "UY", lame_u(LA_B), "m"),
    exp("joint_displacement", "LC1", f"W{LA_N}_1", "UY", lame_u(LA_B), "m"),
    exp("joint_displacement", "LC1", "W0_0", "UZ", 0.0, "m"),
    exp("joint_displacement", "LC1", "W0_1", "UZ", LA_W, "m"),
    exp("joint_displacement", "LC1", f"W{LA_N}_1", "UZ", LA_W, "m"),
    exp("area_center", "LC1", "A0", "S11", lame_sr((la_rs[0] + la_rs[1]) / 2), "Pa"),
    exp("area_center", "LC1", "A0", "S33", lame_st((la_rs[0] + la_rs[1]) / 2), "Pa"),
    exp("area_center", "LC1", f"A{LA_N - 1}", "S11", lame_sr((la_rs[-2] + la_rs[-1]) / 2), "Pa"),
    exp("area_center", "LC1", f"A{LA_N - 1}", "S33", lame_st((la_rs[-2] + la_rs[-1]) / 2), "Pa"),
], tol=MESH_TOL)

# ------------------------------------------------------- V-AXI-002 (0041)
# Solid disk spinning about its axis with the axial displacement held, so
# epsilon_z = 0 everywhere (decision 0041). Its closed form is the plane-stress
# one with nu -> nu/(1 - nu), and the load is the centrifugal body force
# rho omega^2 r per unit volume of the revolution.
DS_B, DS_HZ, DS_RHO, DS_OMEGA, DS_N = 0.2, 0.05, 7850.0, 100.0, 8


def disk_sr(r):
    return (3 - 2 * NU) * DS_RHO * DS_OMEGA**2 * (DS_B**2 - r**2) / (8 * (1 - NU))


def disk_st(r):
    return DS_RHO * DS_OMEGA**2 / (8 * (1 - NU)) * ((3 - 2 * NU) * DS_B**2 - (1 + 2 * NU) * r**2)


def disk_u(r):
    return r * (1 + NU) / E * ((1 - NU) * disk_st(r) - NU * disk_sr(r))


ds_rs = [DS_B * i / DS_N for i in range(DS_N + 1)]
# z held everywhere (epsilon_z = 0) and the radius held on the axis, where a
# radial displacement would tear the point away from the rest of the disk.
ds_joints = [J(f"D{i}_{k}", 0.0, r, k * DS_HZ, [False, i == 0, True, False, False, False])
             for i, r in enumerate(ds_rs) for k in range(2)]
ds_areas = [{"name": f"A{i}", "section": "AX",
             "joints": [f"D{i}_0", f"D{i + 1}_0", f"D{i + 1}_1", f"D{i}_1"]} for i in range(DS_N)]
write("V-AXI-002", "Solid disk spinning about its axis with the ends held: the closed-form body force",
      ["F03-005", "F06-011"], model(
    "V-AXI-002 rotating disk",
    ds_joints, [], [SEC], [{"name": "S"}],
    schema=12,
    materials=[{"name": "STEEL", "e": E, "nu": NU, "unit_weight": 0.0, "mass_density": DS_RHO}],
    area_sections=[dict(name="AX", material="STEEL", thickness=DS_HZ, behavior="Axisymmetric")],
    areas=ds_areas,
    area_loads=[{"pattern": "S", "area": a_["name"], "direction": "Centrifugal",
                 "value": DS_OMEGA} for a_ in ds_areas],
), {"kind": "analytical",
    "source": "Rotating solid disk with epsilon_z = 0: equilibrium and compatibility of the axisymmetric body force rho omega^2 r",
    "derivation": [
        "sigma_r = (3 - 2 nu) rho omega^2 (b^2 - r^2) / (8 (1 - nu)): the plane-stress solution with nu -> nu/(1 - nu)",
        "sigma_theta = rho omega^2 ((3 - 2 nu) b^2 - (1 + 2 nu) r^2) / (8 (1 - nu)); both vanish of the radius at r = b",
        "u = r (1 + nu) ((1 - nu) sigma_theta - nu sigma_r)/E, from epsilon_z = 0 and Hooke's law in three dimensions",
        "u = 0 on the axis, which holds the radius: a point of the axis has no circumference to move on",
        "the centrifugal load is rho omega^2 r per unit volume, integrated with 2 pi r of the revolution",
        "sigma_r vanishes on the free rim and epsilon_r changes sign there, which the last element of this mesh cannot resolve relatively: the stresses are checked in the first and the middle element",
        f"mesh: {DS_N} elements across the radius, so 1 % is the error of the mesh"], }, [
    exp("joint_displacement", "LC1", "D0_0", "UY", 0.0, "m"),
    exp("joint_displacement", "LC1", "D0_1", "UY", 0.0, "m"),
    *([exp("joint_displacement", "LC1", f"D{i}_0", "UY", disk_u(r), "m")
       for i, r in enumerate(ds_rs) if r > 0]),
    exp("joint_displacement", "LC1", f"D{DS_N}_1", "UZ", 0.0, "m"),
    # Stresses in the first and the middle element: sigma_r falls to zero on the
    # free rim and epsilon_r crosses zero inside the last element, which one
    # element of this mesh cannot resolve relatively, and the case says so.
    exp("area_center", "LC1", "A0", "S11", disk_sr((ds_rs[0] + ds_rs[1]) / 2), "Pa"),
    exp("area_center", "LC1", "A0", "S33", disk_st((ds_rs[0] + ds_rs[1]) / 2), "Pa"),
    exp("area_center", "LC1", f"A{DS_N // 2}", "S11", disk_sr((ds_rs[DS_N // 2] + ds_rs[DS_N // 2 + 1]) / 2), "Pa"),
    exp("area_center", "LC1", f"A{DS_N // 2}", "S33", disk_st((ds_rs[DS_N // 2] + ds_rs[DS_N // 2 + 1]) / 2), "Pa"),
], tol=MESH_TOL)
# Cases ported from the branch with the real-file contrasts (decisions 0042 and 0044).
# ---------------------------------------------------------------- load-only frames
# Simply supported beam A-M-B; a load-only frame over M-B carries a downward
# uniform load. Its fixed-end forces reach M and B, so the nodal response is
# that of the beam with the load on its right half (Euler-Bernoulli).
Ln, qn = 6.0, 12_000.0
EIn = E * SEC["i33"]
a_n = Ln / 2
def Mn(x):  # sagging moment, load q on [a_n, L]
    RA = qn * (Ln - a_n) * ((Ln - a_n) / 2) / Ln
    return RA * x - (qn * (x - a_n) ** 2 / 2 if x > a_n else 0.0)
RAn = qn * (Ln - a_n) ** 2 / (2 * Ln)
RBn = qn * (Ln - a_n) - RAn
m_mid = lambda x: x / 2 if x <= a_n else (Ln - x) / 2     # unit downward load at M
m_rotA = lambda x: 1 - x / Ln                             # unit moment at A
defl_mid = simpson(lambda x: Mn(x) * m_mid(x) / EIn, 0, a_n) + simpson(lambda x: Mn(x) * m_mid(x) / EIn, a_n, Ln)
rot_a = simpson(lambda x: Mn(x) * m_rotA(x) / EIn, 0, a_n) + simpson(lambda x: Mn(x) * m_rotA(x) / EIn, a_n, Ln)
PINn = [True, True, True, True, False, False]
ROLn = [False, True, True, False, False, False]
write("V-NULL-001", "Load-only frame: a line load delivered to a simply supported beam", ["F01-014", "F06-003"], model(
    "V-NULL-001 load-only frame",
    [J("A", 0, 0, 0, PINn), J("M", a_n, 0, 0), J("B", Ln, 0, 0, ROLn)],
    [{"name": "F1", "i": "A", "j": "M", "section": "B"}, {"name": "F2", "i": "M", "j": "B", "section": "B"},
     {"name": "N", "i": "M", "j": "B", "section": "B", "load_only": True}],
    [SEC], [{"name": "L"}],
    frame_loads=[{"pattern": "L", "frame": "N", "load": {"kind": "Uniform", "direction": "Gravity", "value": qn}}],
    schema=13,
), {"kind": "analytical", "source": "Simply supported beam with a uniform load on its right half; unit-load method with Simpson integration",
    "derivation": ["R_A = q b^2/(2 L), R_B = q b - R_A, b = L/2", "deflection and end rotation by virtual work",
                   "the load-only frame adds no stiffness: the response is that of the beam alone"]}, [
    exp("joint_reaction", "LC1", "A", "FZ", RAn, "N"),
    exp("joint_reaction", "LC1", "B", "FZ", RBn, "N"),
    exp("joint_displacement", "LC1", "M", "UZ", -defl_mid, "m"),
    exp("joint_displacement", "LC1", "A", "RY", rot_a, "rad"),
    exp("frame_station", "LC1", "F1", "M3", Mn(a_n), "N*m", 1.0),
])

# A load-only frame is not a support: alone, it leaves its far joint free.
write("V-MECH-012", "A joint held only by a load-only frame is a mechanism", ["F01-014", "F08", "stability"], model(
    "V-MECH-012 load-only frame does not hold a joint",
    [J("1", 0, 0, 0, FIX), J("2", 3, 0, 0), J("3", 6, 0, 0)],
    [{"name": "F1", "i": "1", "j": "2", "section": "B"},
     {"name": "N", "i": "2", "j": "3", "section": "B", "load_only": True}],
    [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "2", "values": [0, 0, -1000.0, 0, 0, 0]}],
    schema=13,
), {"kind": "analytical", "source": "Joint 3 has no stiffness: six free rigid-body components", "derivation": ["nullity(K) = 6"]},
    expected_status=[{"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "nullity = 6 (exact)"},
                     {"case": "LC1", "completion": "error", "physical_status": "mechanism", "message_contains": "moves 1/3 joints"}])

# ---------------------------------------------------------------- automatic seismic
# Cantilever column with added masses at z = 3 and 6 m, and a free joint at z = 0
# with mass (it counts in W but takes no force, h = 0). No element mass.
# V = C g (m1 + m2 + m0); F_i = V m_i h_i^k / sum m h^k.
Ls_, gS = 6.0, 9.80665
mS = {"A": 0.0, "Z0": 500.0, "M1": 2000.0, "M2": 1500.0}
zS = {"A": 0.0, "Z0": 0.0, "M1": 3.0, "M2": 6.0}
Cs = 0.3
SECs = {"name": "COL", "material": "STEEL", "area": 0.02, "i33": 4e-4, "i22": 4e-4, "j": 8e-4}
mats_s = [{"name": "STEEL", "e": E, "nu": NU, "unit_weight": 0.0, "mass_density": 0.0}]
EIs = E * SECs["i22"]
def seismic_forces(k):
    W = gS * (mS["Z0"] + mS["M1"] + mS["M2"])
    V = Cs * W
    den = sum(mS[j] * zS[j] ** k for j in ("M1", "M2"))
    return V, {j: V * mS[j] * zS[j] ** k / den for j in ("M1", "M2")}
def tip_x(F1, F2):
    a = zS["M1"]
    return F1 * a**2 * (3 * Ls_ - a) / (6 * EIs) + F2 * Ls_**3 / (3 * EIs)
exp_s = []
for case, k in (("SX1", 1.0), ("SX2", 2.0)):
    V, F = seismic_forces(k)
    exp_s += [exp("joint_reaction", case, "A", "FX", -V, "N"),
              exp("joint_reaction", case, "A", "MY", -(F["M1"] * zS["M1"] + F["M2"] * zS["M2"]), "N*m"),
              exp("joint_displacement", case, "M2", "UX", tip_x(F["M1"], F["M2"]), "m")]
def JMs(name, z, r=None, mass=0.0):
    j = J(name, 0, 0, z, r)
    if mass:
        j["added_mass"] = [mass, mass, mass, 0, 0, 0]
    return j
mdl_s = model(
    "V-SEIS-004 automatic seismic by user coefficient",
    [JMs("A", 0, FIX), JMs("Z0", 0, [False, False, True, True, True, True], mS["Z0"]),
     JMs("M1", 3, None, mS["M1"]), JMs("M2", 6, None, mS["M2"])],
    [{"name": "C1", "i": "A", "j": "M1", "section": "COL"}, {"name": "C2", "i": "M1", "j": "M2", "section": "COL"},
     {"name": "TIE", "i": "A", "j": "Z0", "section": "COL"}],
    [SECs], [{"name": "SX1", "auto_seismic": {"direction": "X", "coefficient": Cs, "exponent": 1.0}},
             {"name": "SX2", "auto_seismic": {"direction": "X", "coefficient": Cs, "exponent": 2.0}}],
    cases=[{"type": "LinearStatic", "name": "SX1", "loads": [{"pattern": "SX1", "scale": 1.0}]},
           {"type": "LinearStatic", "name": "SX2", "loads": [{"pattern": "SX2", "scale": 1.0}]}],
    materials=mats_s, schema=13,
)
mdl_s["joints"][1]["x"] = 1.0
write("V-SEIS-004", "Automatic seismic by a user coefficient, k = 1 and 2", ["F06-010"], mdl_s,
      {"kind": "analytical", "source": "Hand computation of the user-coefficient rule; cantilever deflection by superposition",
       "derivation": ["W = g (sum of masses on joints free in X)", "V = C W", "F_i = V m_i h_i^k / sum m h^k",
                      "a joint at the base level with mass counts in W and takes no force",
                      "tip = F1 a^2 (3L - a)/(6 E I) + F2 L^3/(3 E I)"]}, exp_s)

# Eccentricity through a diaphragm: two equal masses at (0, 0, 3) and (0, B, 3)
# on two cantilever columns tied by a diaphragm. Each takes V/2 in X and
# MZ = -e B (V/2). Base: FX = -V, MZ = B V/2 + e B V (moment of the forces at
# y = B about the origin is -B V/2, then the reaction cancels both).
Be, ee, me = 4.0, 0.05, 1000.0
Ve = Cs * gS * 2 * me
# Diaphragm motion: translation u = V/(2k), k = 3EI/L^3 per column; rotation
# theta = T/K, T = -e B V, K = 2 k (B/2)^2 + 2 G J/L (column twist, tied RZ).
Lc_ = 3.0
k_col = 3 * EIs / Lc_**3
K_rot = 2 * k_col * (Be / 2) ** 2 + 2 * (E / (2 * (1 + NU))) * SECs["j"] / Lc_
theta_e = -ee * Be * Ve / K_rot
u_mid = Ve / (2 * k_col)
# Each column's shear follows its own top displacement: the torque is resisted
# by the couple of the two shears and by the column twist.
exp_e = [exp("joint_reaction", "SX", "A1", "FX", -k_col * (u_mid + theta_e * Be / 2), "N"),
         exp("joint_reaction", "SX", "A2", "FX", -k_col * (u_mid - theta_e * Be / 2), "N"),
         exp("joint_displacement", "SX", "T1", "UX", u_mid + theta_e * Be / 2, "m"),
         exp("joint_displacement", "SX", "T2", "UX", u_mid - theta_e * Be / 2, "m"),
         exp("joint_displacement", "SX", "T1", "RZ", theta_e, "rad")]
mdl_e = model(
    "V-SEIS-005 eccentricity through a diaphragm",
    [J("A1", 0, 0, 0, FIX), J("A2", 0, Be, 0, FIX), JMs("T1", 3, None, me), JMs("T2", 3, None, me)],
    [{"name": "C1", "i": "A1", "j": "T1", "section": "COL"}, {"name": "C2", "i": "A2", "j": "T2", "section": "COL"}],
    [SECs], [{"name": "SX", "auto_seismic": {"direction": "X", "coefficient": Cs, "exponent": 1.0, "eccentricity": ee}}],
    cases=[{"type": "LinearStatic", "name": "SX", "loads": [{"pattern": "SX", "scale": 1.0}]}],
    materials=mats_s, schema=13,
    constraints=[{"kind": "Diaphragm", "name": "D", "axis": "Z", "joints": ["T1", "T2"]}],
)
mdl_e["joints"][3]["y"] = Be
write("V-SEIS-005", "Automatic seismic: accidental eccentricity through a diaphragm", ["F06-010", "F04-005"], mdl_e,
      {"kind": "analytical", "source": "Statics of the generated forces; eccentric moment e B F on each diaphragm joint",
       "derivation": ["V = C g (m1 + m2), F = V/2 at each top joint", "MZ_i = -e B F_i, B = diaphragm size along Y",
                      "column shear = k u_i: the torque splits the base shear unequally",
                      "sum of base MZ = B V/2 + e B V",
                      "u = V/(2k) -/+ theta B/2, theta = -e B V/(2 k (B/2)^2 + 2 G J/L), k = 3 E I/L^3"]}, exp_e)


# ---------------------------------------------------------------- pushover with concentrated plastic hinges
# Bottom-fixed cantilever column under a constant axial preload P and a lateral
# push load H applied at the tip. The base section yields when its force point
# reaches the PyNiteFEA SteelSection interaction surface
#   Phi = p^2 + mz^2 + 3.5 p^2 mz^2 = 1   (p = P/(fy A), mz = M/(fy z33), my = 0)
# Since my = 0, the collapse moment is solved in closed form:
#   mz = sqrt((1 - p^2)/(1 + 3.5 p^2)),  H_cap = fy z33 mz / L.
# Before the hinge the response is linear elastic, so the tip displacement and
# reactions at the collapse load factor are the linear formulas at H_cap.
Lpo, Ppo, Hpo = 4.0, 750_000.0, 20_000.0
fypo, Apo, I33po, z22po, z33po = 250e6, 0.01, 1e-4, 2e-4, 2e-4
ppo = Ppo / (fypo * Apo)
mzpo = math.sqrt((1.0 - ppo**2) / (1.0 + 3.5 * ppo**2))
Mcap_po = fypo * z33po * mzpo
Hcap_po = Mcap_po / Lpo
lambda_po = Hcap_po / Hpo
ux_po = Hcap_po * Lpo**3 / (3 * E * I33po)
uz_po = -Ppo * Lpo / (E * Apo)
ry_po = Hcap_po * Lpo**2 / (2 * E * I33po)
SEC_po = {"name": "B", "material": "STEEL", "area": Apo, "i33": I33po, "i22": I33po, "j": 2e-4,
          "plastic": {"yield_stress": fypo, "z22": z22po, "z33": z33po}}
write("V-PUSH-001", "Concentrated plastic hinge: cantilever under axial preload and lateral pushover, P-M interaction surface",
      ["F12-002", "F12-005"], model(
    "V-PUSH-001 pushover cantilever",
    [J("A", 0, 0, 0, FIX), J("T", 0, 0, Lpo)],
    [{"name": "COL", "i": "A", "j": "T", "section": "B"}],
    [SEC_po], [{"name": "P"}, {"name": "H"}],
    joint_loads=[{"pattern": "P", "joint": "T", "values": [0.0, 0.0, -Ppo, 0.0, 0.0, 0.0]},
                 {"pattern": "H", "joint": "T", "values": [Hpo, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[{"type": "Pushover", "name": "PO",
            "preload": [{"pattern": "P", "scale": 1.0}],
            "push": [{"pattern": "H", "scale": 1.0}],
            "steps": 20, "max_iterations": 30, "mechanism_tol": 1e-3}],
    schema=15,
), {"kind": "analytical",
    "source": "PyNiteFEA SteelSection P-M yield surface (McGuire Eq. 10.18) on a cantilever with axial preload and lateral tip load; linear elastic response up to the base hinge",
    "derivation": [
        "p = P/(fy A) = 0.3; with my = 0, Phi = p^2 + mz^2 + 3.5 p^2 mz^2 = 1 gives mz = sqrt((1-p^2)/(1+3.5 p^2))",
        "base moment magnitude M = H L equals fy z33 mz at the base hinge, so load factor = (fy z33 mz / L) / H_full",
        f"mz = {mzpo:.12g}; collapse load factor = {lambda_po:.12g}",
        "before the hinge, u_x = H L^3/(3 E I33), u_z = -P L/(E A), r_y = H L^2/(2 E I33)",
        "reactions at base: FX = -H, FZ = +P, MY = -H L"]}, [
    exp("pushover_load_factor", "PO", "", "", lambda_po, "1"),
    exp("pushover_active_hinges", "PO", "", "", 1.0, "1"),
    exp("joint_displacement", "PO", "T", "UX", ux_po, "m"),
    exp("joint_displacement", "PO", "T", "UZ", uz_po, "m"),
    exp("joint_displacement", "PO", "T", "RY", ry_po, "rad"),
    exp("joint_reaction", "PO", "A", "FX", -Hcap_po, "N"),
    exp("joint_reaction", "PO", "A", "FZ", Ppo, "N"),
    exp("joint_reaction", "PO", "A", "MY", -Mcap_po, "N*m"),
])

# ---------------------------------------------------------------- linearized buckling (decision 0047)
# Independent continuum beam-column stability functions for a 2D portal frame
# in the X-Z plane (columns vertical +Z, beam horizontal +X, global DOFs
# [ux, uz, ry]). Columns carry axial compression P = lambda * P_ref; the beam
# carries no axial force. The 6x6 reduced tangent matrix on the two top joints
# is exact for beam-column members (not the cubic FE discretization), and its
# first loss of positive definiteness gives the critical load factor.
def _matmul(a, b):
    n, m, q = len(a), len(b), len(b[0])
    return [[sum(a[i][k] * b[k][j] for k in range(m)) for j in range(q)] for i in range(n)]


def _transpose(a):
    return [list(row) for row in zip(*a)]


def _beam_column_local(length, ea, ei, p):
    k = [[0.0] * 6 for _ in range(6)]
    k[0][0] = k[3][3] = ea / length
    k[0][3] = k[3][0] = -ea / length
    if p > 0.0:
        phi = length * math.sqrt(p / ei)
        den = 2.0 * (1.0 - math.cos(phi)) - phi * math.sin(phi)
        s1 = phi**3 * math.sin(phi) / den
        s2 = phi**2 * (1.0 - math.cos(phi)) / den
        s3 = phi * (math.sin(phi) - phi * math.cos(phi)) / den
        s4 = phi * (phi - math.sin(phi)) / den
        fac = ei / length**3
        block = [
            [s1 * fac, s2 * length * fac, -s1 * fac, s2 * length * fac],
            [s2 * length * fac, s3 * length**2 * fac, -s2 * length * fac, s4 * length**2 * fac],
            [-s1 * fac, -s2 * length * fac, s1 * fac, -s2 * length * fac],
            [s2 * length * fac, s4 * length**2 * fac, -s2 * length * fac, s3 * length**2 * fac],
        ]
    else:
        fac = ei / length**3
        block = [
            [12.0 * fac, 6.0 * length * fac, -12.0 * fac, 6.0 * length * fac],
            [6.0 * length * fac, 4.0 * length**2 * fac, -6.0 * length * fac, 2.0 * length**2 * fac],
            [-12.0 * fac, -6.0 * length * fac, 12.0 * fac, -6.0 * length * fac],
            [6.0 * length * fac, 2.0 * length**2 * fac, -6.0 * length * fac, 4.0 * length**2 * fac],
        ]
    idx = [1, 2, 4, 5]
    for a, ia in enumerate(idx):
        for b, ib in enumerate(idx):
            k[ia][ib] = block[a][b]
    return k


def _member_global(length, ea, ei, p, t):
    kl = _beam_column_local(length, ea, ei, p)
    big = [[0.0] * 6 for _ in range(6)]
    for node in range(2):
        for i in range(3):
            for j in range(3):
                big[3 * node + i][3 * node + j] = t[i][j]
    return _matmul(_transpose(big), _matmul(kl, big))


def _portal_tangent(lam, pref, h, b, e, area, i33):
    ea, ei = e * area, e * i33
    # vertical column: local [u1=uz, u2=ux, r3=ry]; horizontal beam: [ux, uz, -ry]
    tc = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
    tb = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]]
    k = [[0.0] * 6 for _ in range(6)]
    p = lam * pref
    for node in range(2):
        kc = _member_global(h, ea, ei, p, tc)
        for r in range(3):
            for c in range(3):
                k[3 * node + r][3 * node + c] += kc[3 + r][3 + c]
    kb = _member_global(b, ea, ei, 0.0, tb)
    for r in range(6):
        for c in range(6):
            k[r][c] += kb[r][c]
    return k


def _is_positive_definite(m):
    a = [row[:] for row in m]
    n = len(a)
    for i in range(n):
        piv = a[i][i]
        if not (piv > 0.0):
            return False
        for r in range(i + 1, n):
            f = a[r][i] / piv
            if f != 0.0:
                for c in range(i + 1, n):
                    a[r][c] -= f * a[i][c]
    return True


def portal_buckling_factor(pref, h, b, e, area, i33):
    def pd(lam):
        return _is_positive_definite(_portal_tangent(lam, pref, h, b, e, area, i33))
    assert pd(0.0)
    hi = 1.0
    while pd(hi):
        hi *= 2.0
        if hi > 1e6:
            raise RuntimeError("no buckling factor found")
    lo = 0.0
    for _ in range(70):
        mid = 0.5 * (lo + hi)
        if pd(mid):
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


# ---------------------------------------------------------------- linearized buckling cases
Lb, Ab, Ib33, Ib22, Pb = 5.0, 0.01, 1e-4, 4e-4, 1e6
buck_seg = 64
pcr_weak = math.pi**2 * E * Ib33 / (4.0 * Lb**2)
pcr_strong = math.pi**2 * E * Ib22 / (4.0 * Lb**2)
write("V-BUCK-001", "Linearized buckling of a fixed-free column: weak and strong axis Euler loads",
      ["F08-006", "F08-001"], model(
    "V-BUCK-001 Euler buckling column",
    [J("A", 0, 0, 0, FIX), J("T", 0, 0, Lb)],
    [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": buck_seg}}],
    [{"name": "B", "material": "STEEL", "area": Ab, "i33": Ib33, "i22": Ib22, "j": 1e-4}],
    [{"name": "P"}],
    joint_loads=[{"pattern": "P", "joint": "T", "values": [0.0, 0.0, -Pb, 0.0, 0.0, 0.0]}],
    cases=[{"type": "Buckling", "name": "BUCK", "loads": [{"pattern": "P", "scale": 1.0}],
            "modes": 2, "tolerance": 1e-10}],
    schema=17,
), {"kind": "analytical",
    "source": "Euler buckling of a fixed-free column: P_cr = pi^2 EI/(4 L^2); two bending planes with I33 and I22",
    "derivation": [
        "the linear static reference state gives uniform axial compression P_ref in the column",
        "the critical load factors are P_cr/P_ref for weak (I33) and strong (I22) bending planes",
        f"P_cr,weak/P_ref = {pcr_weak / Pb:.12g}, P_cr,strong/P_ref = {pcr_strong / Pb:.12g}",
        "reference linear static tip shortening UZ = -P_ref L/(E A), base reaction FZ = P_ref"]}, [
    exp("buckling_load_factor", "BUCK", "1", "", pcr_weak / Pb, "1"),
    exp("buckling_load_factor", "BUCK", "2", "", pcr_strong / Pb, "1"),
    exp("joint_displacement", "BUCK", "T", "UZ", -Pb * Lb / (E * Ab), "m"),
    exp("joint_reaction", "BUCK", "A", "FZ", Pb, "N"),
    exp("frame_station", "BUCK", "COL", "P", -Pb, "N", 0.5),
])

Hf, Bf, Af, If33, If22, Jf, Pf = 4.0, 6.0, 0.01, 1e-4, 2e-4, 1e-4, 1e6
lam_frame = portal_buckling_factor(Pf, Hf, Bf, E, Af, If33)
write("V-BUCK-002", "Linearized buckling of a fixed-base portal frame: sway mode against beam-column stability functions",
      ["F08-006", "F08-001"], model(
    "V-BUCK-002 portal frame buckling",
    [J("BL", 0, 0, 0, FIX), J("BR", Bf, 0, 0, FIX),
     J("TL", 0, 0, Hf, [False, True, False, True, False, True]),
     J("TR", Bf, 0, Hf, [False, True, False, True, False, True])],
    [{"name": "CL", "i": "BL", "j": "TL", "section": "B", "auto_mesh": {"segments": buck_seg}},
     {"name": "CR", "i": "BR", "j": "TR", "section": "B", "auto_mesh": {"segments": buck_seg}},
     {"name": "BEAM", "i": "TL", "j": "TR", "section": "B", "auto_mesh": {"segments": buck_seg}}],
    [{"name": "B", "material": "STEEL", "area": Af, "i33": If33, "i22": If22, "j": Jf}],
    [{"name": "P"}],
    joint_loads=[{"pattern": "P", "joint": "TL", "values": [0.0, 0.0, -Pf, 0.0, 0.0, 0.0]},
                 {"pattern": "P", "joint": "TR", "values": [0.0, 0.0, -Pf, 0.0, 0.0, 0.0]}],
    cases=[{"type": "Buckling", "name": "BUCK", "loads": [{"pattern": "P", "scale": 1.0}],
            "modes": 1, "tolerance": 1e-10}],
    schema=17,
), {"kind": "analytical",
    "source": "Exact 2D portal-frame tangent stiffness with beam-column stability functions (continuum, no FE mesh); first loss of positive definiteness by bisection in tools/gen_cases.py",
    "derivation": [
        "columns of height H and beam of span B, E, A, I33; fixed bases; vertical reference loads P_ref at both top joints -> column compression lambda P_ref",
        "for each member the exact beam-column stiffness uses phi = kL and s1..s4; the beam has P=0 and the axial EA/L terms are retained",
        "the 6x6 top-joint matrix K(lambda) (UX, UZ, RY at both tops) is tested for positive definiteness; the first zero eigenvalue gives the critical factor",
        f"lambda_cr = {lam_frame:.12g}; reference linear static top shortening UZ = -P_ref H/(E A) = {-Pf * Hf / (E * Af):.12g} m"]}, [
    exp("buckling_load_factor", "BUCK", "1", "", lam_frame, "1"),
    exp("joint_displacement", "BUCK", "TL", "UZ", -Pf * Hf / (E * Af), "m"),
    exp("joint_displacement", "BUCK", "TR", "UZ", -Pf * Hf / (E * Af), "m"),
    exp("joint_reaction", "BUCK", "BL", "FZ", Pf, "N"),
    exp("joint_reaction", "BUCK", "BR", "FZ", Pf, "N"),
])

# ---------------------------------------------------------------- path control (decision 0046)
# A one-degree-of-freedom fiber bar (joint 2 only free in UX): uniform axial
# strain eps = u/L and four equal fibers, so the internal force is A * sigma(eps).
# The reference load is P_ref = 500 kN; the load factor is lambda = F_int / P_ref.
Lc, Ac, fyc = 2.0, 1e-3, 250e6
fib_ctrl = [{"area": Ac / 4.0, "y": y, "z": z} for y in (-0.02, 0.02) for z in (-0.02, 0.02)]
Pc = 500_000.0
Fyc = fyc * Ac
uyc = fyc / E * Lc
uc_target = 0.02
steps_ctrl = 8
lam_ctrl = Fyc / Pc
work_ctrl = Fyc * (uc_target - 0.5 * uyc)
write("V-CTRL-001", "Displacement control of an elastic-perfectly plastic fiber bar: collapse plateau against the closed form",
      ["F12-005", "F12-001", "F08-004"], model(
    "V-CTRL-001 displacement control plateau",
    [J("1", 0, 0, 0, FIX), J("2", Lc, 0, 0, [False, True, True, True, True, True])],
    [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "S", "j": 1e-6, "fibers": fib_ctrl}], [{"name": "P"}],
    materials=[{"name": "S", "e": E, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "ElasticPerfectlyPlastic", "yield_stress": fyc}}],
    joint_loads=[{"pattern": "P", "joint": "2", "values": [Pc, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[{"type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "P", "scale": 1.0}],
            "geometric": "None", "steps": steps_ctrl, "max_iterations": 50, "tolerance": 1e-11,
            "control": {"type": "Displacement", "joint": "2", "component": "UX", "target": uc_target}}],
    schema=16,
), {"kind": "analytical",
    "source": "Uniaxial elastic-perfectly plastic bar under prescribed tip displacement: yield plateau, closed form",
    "derivation": [
        f"yield displacement uy = fy L / E = {uyc:.12g} m; yield force Fy = fy A = {Fyc:.12g} N",
        f"target u = {uc_target} m in {steps_ctrl} increments; load factor lambda = Fy / P_ref = {lam_ctrl:.12g}",
        "external work along the equilibrium path: 0.5 Fy uy + Fy (u - uy)",
        "reaction at the fixed end FX = -Fy; axial force P = +Fy"]}, [
    exp("joint_displacement", "NL", "2", "UX", uc_target, "m"),
    exp("nonlinear_load_factor", "NL", "", "", lam_ctrl, "1"),
    exp("nonlinear_controlled_displacement", "NL", "", "", uc_target, "m"),
    exp("joint_reaction", "NL", "1", "FX", -Fyc, "N"),
    exp("frame_station", "NL", "BAR", "P", Fyc, "N", 0.5),
    exp("external_work", "NL", "", "", work_ctrl, "J"),
])

# Softening fiber bar (Bilinear with b = -0.05) under one cylindrical
# arc-length increment from the origin. The equilibrium on the post-peak
# branch is lambda(u) = (Fy + k_post (u - uy)) / P_ref, and the CALM sphere is
# u^2 + (psi P_ref lambda)^2 = dL^2; solving the quadratic gives u and lambda.
bct = -0.05
psi_arc, dl_arc = 1e-8, 0.02
kpost = bct * E * Ac / Lc
c1 = kpost / Pc
c0 = (Fyc - kpost * uyc) / Pc
p2 = (psi_arc * Pc) ** 2
qa = 1.0 + p2 * c1 * c1
qb = 2.0 * p2 * c0 * c1
qc = p2 * c0 * c0 - dl_arc * dl_arc
disc = qb * qb - 4.0 * qa * qc
assert disc > 0.0
roots = [(-qb + math.sqrt(disc)) / (2.0 * qa), (-qb - math.sqrt(disc)) / (2.0 * qa)]
post_peak = [r for r in roots if r > uyc]
assert len(post_peak) == 1, post_peak
u_arc = post_peak[0]
fint_arc = Fyc + kpost * (u_arc - uyc)
lam_arc = fint_arc / Pc
assert abs(u_arc**2 + p2 * lam_arc**2 - dl_arc**2) < 1e-18
write("V-CTRL-002", "Cylindrical arc-length on a softening fiber bar: post-peak limit point against the closed form",
      ["F12-005", "F12-001", "F08-004"], model(
    "V-CTRL-002 arc-length softening bar",
    [J("1", 0, 0, 0, FIX), J("2", Lc, 0, 0, [False, True, True, True, True, True])],
    [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "S", "j": 1e-6, "fibers": fib_ctrl}], [{"name": "P"}],
    materials=[{"name": "S", "e": E, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "Bilinear", "yield_stress": fyc, "hardening": bct}}],
    joint_loads=[{"pattern": "P", "joint": "2", "values": [Pc, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    cases=[{"type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "P", "scale": 1.0}],
            "geometric": "None", "steps": 1, "max_iterations": 50, "tolerance": 1e-11,
            "control": {"type": "ArcLength", "psi": psi_arc, "step_length": dl_arc,
                        "initial_step_length": dl_arc, "min_step_length": 0.0,
                        "required_iterations": 3, "max_restarts": 4}}],
    schema=16,
), {"kind": "analytical",
    "source": "Bilinear kinematic-hardening/softening fiber bar (b = -0.05) with one OOFEM CALM cylindrical arc-length increment",
    "derivation": [
        f"post-yield slope k_post = b E A / L = {kpost:.12g} N/m; equilibrium lambda(u) = (Fy + k_post (u - uy))/P_ref",
        f"arc-length constraint ||Δu||^2 + (psi P_ref Δlambda)^2 = dL^2 with psi = {psi_arc:g}, dL = {dl_arc}",
        "the quadratic in u has one root above uy (the forward post-peak branch); its equilibrium point gives u and lambda",
        f"u = {u_arc:.12g} m, lambda = {lam_arc:.12g}, internal force = {fint_arc:.12g} N"]}, [
    exp("joint_displacement", "NL", "2", "UX", u_arc, "m"),
    exp("nonlinear_load_factor", "NL", "", "", lam_arc, "1"),
    exp("joint_reaction", "NL", "1", "FX", -fint_arc, "N"),
    exp("frame_station", "NL", "BAR", "P", fint_arc, "N", 0.5),
])

# ---------------------------------------------------------------- co-rotational large displacements and P-Delta with fibers (decision 0048)
# 1) Elastic cantilever under a tip moment: constant curvature circular arc.
Lco = 5.0
Ico = 1e-4
Aco = 0.01
theta_co = 1.0
Mco = theta_co * E * Ico / Lco
ux_co = Lco * math.sin(theta_co) / theta_co - Lco
uz_co = Lco * (1.0 - math.cos(theta_co)) / theta_co
coro_seg = 16
write("V-CORO-001", "Co-rotational cantilever under a tip moment: large-rotation circular arc", ["F12-004", "F08-001", "F18"], model(
    "V-CORO-001 co-rotational cantilever",
    [J("A", 0, 0, 0, FIX), J("T", Lco, 0, 0)],
    [{"name": "BEAM", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": coro_seg}}],
    [{"name": "B", "material": "STEEL", "area": Aco, "i33": Ico, "i22": 2 * Ico, "j": 2e-4}],
    [{"name": "M"}],
    joint_loads=[{"pattern": "M", "joint": "T", "values": [0.0, 0.0, 0.0, 0.0, -Mco, 0.0]}],
    cases=[{"type": "NonlinearStatic", "name": "CORO", "loads": [{"pattern": "M", "scale": 1.0}],
            "geometric": "Corotational", "steps": 8, "max_iterations": 80, "tolerance": 1e-10}],
    schema=18,
), {"kind": "analytical",
    "source": "Euler-Bernoulli beam under a pure end moment: constant curvature kappa = M/(E I), circular arc of angle theta = M L/(E I)",
    "derivation": [
        f"theta = M L/(E I) = {theta_co:g} rad; tip rotation RY = -theta",
        "tip displacement of the circular arc of length L: UX = L sin(theta)/theta - L, UZ = L (1-cos(theta))/theta",
        "base reaction moment MY = M; 16 equal co-rotational segments, mesh error below the declared 1 % tolerance",
    ]}, [
    exp("joint_displacement", "CORO", "T", "UX", ux_co, "m"),
    exp("joint_displacement", "CORO", "T", "UZ", uz_co, "m"),
    exp("joint_displacement", "CORO", "T", "RY", -theta_co, "rad"),
    exp("joint_reaction", "CORO", "A", "MY", Mco, "N*m"),
], tol=MESH_TOL)

# 2) P-Delta with a fiber section: cantilever column with compression and tip lateral load.
Lpd = 5.0
Apd = 0.01
Ipd = 4e-6
Ppd = 20_000.0
Hpd = 100.0
Epd = E
kpd = math.sqrt(Ppd / (Epd * Ipd))
w_pd_f = Hpd / (Ppd * kpd) * (math.tan(kpd * Lpd) - kpd * Lpd)
rot_pd_f = Hpd / Ppd * (1.0 / math.cos(kpd * Lpd) - 1.0)
M0_pd_f = Hpd * math.tan(kpd * Lpd) / kpd
uz_pd_f = -Ppd * Lpd / (Epd * Apd)
fib_pd = [
    {"area": 0.0025, "y": -0.02, "z": -0.02},
    {"area": 0.0025, "y": 0.02, "z": -0.02},
    {"area": 0.0025, "y": -0.02, "z": 0.02},
    {"area": 0.0025, "y": 0.02, "z": 0.02},
]
write("V-CORO-002", "P-Delta with a fiber section: beam-column cantilever against the exact stability functions",
      ["F12-004", "F08-005", "F12-002"], model(
    "V-CORO-002 P-Delta fiber column",
    [J("A", 0, 0, 0, FIX), J("T", 0, 0, Lpd)],
    [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 32}}],
    [{"name": "B", "material": "STEEL", "j": 1e-6, "fibers": fib_pd}],
    [{"name": "L"}],
    materials=[{"name": "STEEL", "e": Epd, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "Bilinear", "yield_stress": 1e9, "hardening": 0.01}}],
    joint_loads=[{"pattern": "L", "joint": "T", "values": [Hpd, 0.0, -Ppd, 0.0, 0.0, 0.0]}],
    cases=[{"type": "NonlinearStatic", "name": "PD", "loads": [{"pattern": "L", "scale": 1.0}],
            "geometric": "PDelta", "steps": 4, "max_iterations": 50, "tolerance": 1e-11}],
    schema=18,
), {"kind": "analytical",
    "source": "Beam-column with constant axial compression and tip lateral load: exact Euler-Bernoulli stability functions, fibers all elastic (fy = 1 GPa)",
    "derivation": [
        "EI w_xxxx + P w_xx = 0, k^2 = P/(E I)",
        "tip deflection H (tan(kL) - kL)/(P k), tip rotation H (sec(kL) - 1)/P",
        "base moment -H tan(kL)/k; reactions FX = -H, FZ = P; axial shortening -P L/(E A)",
        "fiber section: four equal fibers give A = 0.01 m^2 and I33 = I22 = 4e-6 m^4; stress stays far below fy",
    ]}, [
    exp("joint_displacement", "PD", "T", "UX", w_pd_f, "m"),
    exp("joint_displacement", "PD", "T", "UZ", uz_pd_f, "m"),
    exp("joint_displacement", "PD", "T", "RY", rot_pd_f, "rad"),
    exp("joint_reaction", "PD", "A", "FX", -Hpd, "N"),
    exp("joint_reaction", "PD", "A", "FZ", Ppd, "N"),
    exp("joint_reaction", "PD", "A", "MY", -M0_pd_f, "N*m"),
])

# 3) Co-rotational fiber cantilever with yielding fibers under a pure end moment.
Lcf = 5.0
depth_cf, width_cf = 0.3, 0.2
ny_cf, nz_cf = 20, 4
dy_cf, dz_cf = depth_cf / ny_cf, width_cf / nz_cf
fib_cf = []
for iy in range(ny_cf):
    y = -depth_cf / 2 + (iy + 0.5) * dy_cf
    for iz in range(nz_cf):
        z = -width_cf / 2 + (iz + 0.5) * dz_cf
        fib_cf.append({"area": dy_cf * dz_cf, "y": y, "z": z})
kappa_cf = 0.2
theta_cf = kappa_cf * Lcf


def stress_cf(eps):
    ey = fynl / E
    if abs(eps) <= ey:
        return E * eps
    return math.copysign(fynl + bnl * E * (abs(eps) - ey), eps)


M_cf = sum(-f["y"] * stress_cf(-f["y"] * kappa_cf) * f["area"] for f in fib_cf)
nseg_cf = 8
joints_cf = [J("J0", 0.0, 0.0, 0.0, FIX)]
for k in range(1, nseg_cf + 1):
    joints_cf.append(J(f"J{k}", Lcf * k / nseg_cf, 0.0, 0.0, [False, True, False, True, False, True]))
frames_cf = [{"name": f"B{k}", "i": f"J{k}", "j": f"J{k + 1}", "section": "B"} for k in range(nseg_cf)]
ux_cf = Lcf * math.sin(theta_cf) / theta_cf - Lcf
uz_cf = Lcf * (1.0 - math.cos(theta_cf)) / theta_cf
write("V-CORO-003", "Co-rotational fiber cantilever with yielding fibers under pure moment: circular arc against the independent fiber sum",
      ["F12-004", "F12-002", "F12-001"], model(
    "V-CORO-003 co-rotational nonlinear fiber cantilever",
    joints_cf, frames_cf,
    [{"name": "B", "material": "S", "j": 1e-4, "fibers": fib_cf}],
    [{"name": "M"}],
    materials=[{"name": "S", "e": E, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "Bilinear", "yield_stress": fynl, "hardening": bnl}}],
    joint_loads=[{"pattern": "M", "joint": f"J{nseg_cf}", "values": [0.0, 0.0, 0.0, 0.0, -M_cf, 0.0]}],
    cases=[{"type": "NonlinearStatic", "name": "CORO", "loads": [{"pattern": "M", "scale": 1.0}],
            "geometric": "Corotational", "steps": 8, "max_iterations": 80, "tolerance": 1e-8}],
    schema=18,
), {"kind": "analytical",
    "source": "Bilinear fiber section under constant pure moment: independent fiber stress sum in tools/gen_cases.py gives kappa and M; circular arc elastica of length L and angle theta = kappa L",
    "derivation": [
        "fiber strain eps = -y kappa; bilinear stress from fy = 250 MPa, E = 200 GPa, b = 0.01",
        "M = sum(-y stress A); with M applied at the tip every section has this moment and curvature kappa = 0.2 1/m",
        "continuum circular arc: tip RY = -kappa L = -1 rad, UX = L sin(theta)/theta - L, UZ = L (1-cos(theta))/theta",
        "8 co-rotational planar segments with out-of-plane DOFs restrained; mesh error below the declared 1 % tolerance",
    ]}, [
    exp("joint_displacement", "CORO", f"J{nseg_cf}", "UX", ux_cf, "m"),
    exp("joint_displacement", "CORO", f"J{nseg_cf}", "UZ", uz_cf, "m"),
    exp("joint_displacement", "CORO", f"J{nseg_cf}", "RY", -theta_cf, "rad"),
    exp("joint_reaction", "CORO", "J0", "MY", M_cf, "N*m"),
], tol=MESH_TOL)


# ---------------------------------------------------------------- links, cables and tendons (decision 0050)
# V-LINK-001: linear springs in global components UX and RX.
kl_u, kl_r, Pl_u, Pl_r = 2e5, 1e5, 1000.0, 400.0
ul_u, ul_r = Pl_u / kl_u, Pl_r / kl_r
write("V-LINK-001", "Two-joint linear link: axial and rotational springs against the equivalent spring",
      ["F04-007"], model(
    "V-LINK-001 linear link",
    [J("A", 0, 0, 0, FIX), J("B", 1, 0, 0, [False, True, True, False, True, True])],
    [], [SEC], [{"name": "L"}],
    joint_loads=[{"pattern": "L", "joint": "B", "values": [Pl_u, 0.0, 0.0, Pl_r, 0.0, 0.0]}],
    links=[{"name": "L1", "i": "A", "j": "B", "components": [
        {"component": "UX", "law": {"kind": "Elastic", "stiffness": kl_u}},
        {"component": "RX", "law": {"kind": "Elastic", "stiffness": kl_r}},
    ]}],
    schema=20,
), {"kind": "analytical", "source": "Two independent linear springs on global UX and RX between joints A and B: F = k delta",
    "derivation": [
        f"UX: u = P/k = {Pl_u}/{kl_u} = {ul_u} m; RX: theta = M/k = {Pl_r}/{kl_r} = {ul_r} rad",
        "link relative displacement is u_B - u_A and link force at J is k delta; reaction at A is -force",
        f"external work = 0.5 (P u + M theta) = {0.5 * (Pl_u * ul_u + Pl_r * ul_r)} J",
    ]}, [
    exp("joint_displacement", "LC1", "B", "UX", ul_u, "m"),
    exp("joint_displacement", "LC1", "B", "RX", ul_r, "rad"),
    exp("joint_reaction", "LC1", "A", "FX", -Pl_u, "N"),
    exp("joint_reaction", "LC1", "A", "MX", -Pl_r, "N*m"),
    exp("link_relative", "LC1", "L1", "UX", ul_u, "m"),
    exp("link_relative", "LC1", "L1", "RX", ul_r, "rad"),
    exp("link_force", "LC1", "L1", "FX", Pl_u, "N"),
    exp("link_force", "LC1", "L1", "MX", Pl_r, "N*m"),
    exp("external_work", "LC1", "", "", 0.5 * (Pl_u * ul_u + Pl_r * ul_r), "J"),
])

# V-LINK-002: gap and hook links in parallel with an axial bar.
kf_l, kg_l, kh_l, gg_l, gh_l = 1e6, 2e6, 3e6, 0.001, 0.002
Pt_l, Pc_l = 5000.0, -8000.0
u_gap_t = (Pt_l + kh_l * gh_l) / (kf_l + kh_l)
fgap_t, fhook_t = 0.0, kh_l * (u_gap_t - gh_l)
u_gap_c = (Pc_l - kg_l * gg_l) / (kf_l + kg_l)
fgap_c, fhook_c = kg_l * (u_gap_c + gg_l), 0.0
write("V-LINK-002", "Gap and hook links parallel to an axial bar: opening and closing against the closed form",
      ["F12-003", "F04-007"], model(
    "V-LINK-002 gap and hook",
    [J("A", 0, 0, 0, FIX), J("B", 1, 0, 0, [False, True, True, True, True, True])],
    [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
    [{"name": "B", "material": "LIN", "area": 1.0, "i33": 1.0, "i22": 1.0, "j": 1.0}],
    [{"name": "TENS"}, {"name": "COMP"}],
    materials=[{"name": "LIN", "e": kf_l, "nu": 0.3, "unit_weight": 0.0}],
    joint_loads=[{"pattern": "TENS", "joint": "B", "values": [Pt_l, 0.0, 0.0, 0.0, 0.0, 0.0]},
                 {"pattern": "COMP", "joint": "B", "values": [Pc_l, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    links=[
        {"name": "GAP", "i": "A", "j": "B", "components": [
            {"component": "UX", "law": {"kind": "Gap", "stiffness": kg_l, "gap": gg_l}}
        ]},
        {"name": "HOOK", "i": "A", "j": "B", "components": [
            {"component": "UX", "law": {"kind": "Hook", "stiffness": kh_l, "gap": gh_l}}
        ]},
    ],
    cases=[
        {"type": "NonlinearStatic", "name": "T", "loads": [{"pattern": "TENS", "scale": 1.0}],
         "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11},
        {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "COMP", "scale": 1.0}],
         "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11},
    ],
    schema=20,
), {"kind": "analytical", "source": "Gap (open for delta > -gap, F = k(delta+gap) below) and hook (slack below gap, F = k(delta-gap) above) parallel to an axial bar",
    "derivation": [
        f"tension P = {Pt_l}: gap open, hook active; {kf_l} u + {kh_l}(u - {gh_l}) = {Pt_l} gives u = {u_gap_t} m, hook force {fhook_t} N",
        f"compression P = {Pc_l}: hook slack, gap active; {kf_l} u + {kg_l}(u + {gg_l}) = {Pc_l} gives u = {u_gap_c} m, gap force {fgap_c} N",
        f"frame axial force kf u = {kf_l * u_gap_t} N in tension and {kf_l * u_gap_c} N in compression; reactions are -P",
    ]}, [
    exp("joint_displacement", "T", "B", "UX", u_gap_t, "m"),
    exp("joint_reaction", "T", "A", "FX", -Pt_l, "N"),
    exp("link_relative", "T", "GAP", "UX", u_gap_t, "m"),
    exp("link_force", "T", "GAP", "FX", fgap_t, "N"),
    exp("link_force", "T", "HOOK", "FX", fhook_t, "N"),
    exp("frame_station", "T", "BAR", "P", kf_l * u_gap_t, "N", 0.5),
    exp("joint_displacement", "C", "B", "UX", u_gap_c, "m"),
    exp("joint_reaction", "C", "A", "FX", -Pc_l, "N"),
    exp("link_relative", "C", "GAP", "UX", u_gap_c, "m"),
    exp("link_force", "C", "GAP", "FX", fgap_c, "N"),
    exp("link_force", "C", "HOOK", "FX", fhook_c, "N"),
    exp("frame_station", "C", "BAR", "P", kf_l * u_gap_c, "N", 0.5),
])

# V-LINK-003: bilinear kinematic-hardening link parallel to an axial bar.
kb_l, fy_l, hb_l, Pb_l = 2e6, 4000.0, 0.1, 10000.0
uy_b = fy_l / kb_l
u_bil = uy_b + (Pb_l - (kf_l * uy_b + fy_l)) / (kf_l + hb_l * kb_l)
f_bil = fy_l + hb_l * kb_l * (u_bil - uy_b)
write("V-LINK-003", "Bilinear kinematic-hardening link parallel to an axial bar against the closed form",
      ["F12-003", "F04-007"], model(
    "V-LINK-003 bilinear link",
    [J("A", 0, 0, 0, FIX), J("B", 1, 0, 0, [False, True, True, True, True, True])],
    [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
    [{"name": "B", "material": "LIN", "area": 1.0, "i33": 1.0, "i22": 1.0, "j": 1.0}],
    [{"name": "P"}],
    materials=[{"name": "LIN", "e": kf_l, "nu": 0.3, "unit_weight": 0.0}],
    joint_loads=[{"pattern": "P", "joint": "B", "values": [Pb_l, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    links=[{"name": "SLIP", "i": "A", "j": "B", "components": [
        {"component": "UX", "law": {"kind": "Bilinear", "stiffness": kb_l, "yield_force": fy_l, "hardening": hb_l}}
    ]}],
    cases=[{"type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "P", "scale": 1.0}],
            "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11}],
    schema=20,
), {"kind": "analytical", "source": "Bilinear kinematic-hardening link F = fy + b k (u - uy) after yield uy = fy/k, parallel to an axial bar kf",
    "derivation": [
        f"yield displacement uy = {fy_l}/{kb_l} = {uy_b} m; total force at yield = kf uy + fy = {kf_l * uy_b + fy_l} N",
        f"post-yield tangent kf + b kb = {kf_l + hb_l * kb_l} N/m; u = uy + (P - Fy_total)/tangent = {u_bil} m",
        f"link force = {f_bil} N, frame axial force = {kf_l * u_bil} N, reaction = -P",
    ]}, [
    exp("joint_displacement", "NL", "B", "UX", u_bil, "m"),
    exp("joint_reaction", "NL", "A", "FX", -Pb_l, "N"),
    exp("link_relative", "NL", "SLIP", "UX", u_bil, "m"),
    exp("link_force", "NL", "SLIP", "FX", f_bil, "N"),
    exp("frame_station", "NL", "BAR", "P", kf_l * u_bil, "N", 0.5),
    exp("nonlinear_load_factor", "NL", "", "", 1.0, "1"),
])

# V-CABLE-001: parabolic sag cable, self-weight reactions and tension.
wc_l, Ac_l, Lc_l, fc_l = 1000.0, 0.001, 10.0, 0.25
w_cable = wc_l * Ac_l
H_cable = w_cable * Lc_l**2 / (8.0 * fc_l)
write("V-CABLE-001", "Taut cable with parabolic sag under self-weight: anchor reactions and tension",
      ["F05-001"], model(
    "V-CABLE-001 sag cable",
    [J("A", 0, 0, 0, FIX), J("B", Lc_l, 0, 0, FIX)],
    [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
    [{"name": "B", "material": "ZERO", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 1e-4}],
    [{"name": "SW", "self_weight_multiplier": 1.0}],
    materials=[{"name": "ZERO", "e": E, "nu": NU, "unit_weight": 0.0},
               {"name": "CABLE", "e": E, "nu": NU, "unit_weight": wc_l}],
    cables=[{"name": "C1", "i": "A", "j": "B", "material": "CABLE", "area": Ac_l, "sag": fc_l}],
    cases=[{"type": "LinearStatic", "name": "SW", "loads": [{"pattern": "SW", "scale": 1.0}]}],
    schema=20,
), {"kind": "analytical", "source": "Parabolic cable approximation: H = w L^2/(8 f), vertical anchor reactions w L/2 at the two supports",
    "derivation": [
        f"weight per length w = unit_weight A = {w_cable} N/m; sag f = {fc_l} m gives H = w L^2/(8 f) = {H_cable} N",
        f"self-weight w L = {w_cable * Lc_l} N goes half ({w_cable * Lc_l / 2} N) to each anchor joint",
        "reactions at fixed anchors are horizontal ±H (outward) and vertical +wL/2 (upward); cable tension is H",
    ]}, [
    exp("joint_reaction", "SW", "A", "FX", -H_cable, "N"),
    exp("joint_reaction", "SW", "A", "FZ", w_cable * Lc_l / 2.0, "N"),
    exp("joint_reaction", "SW", "B", "FX", H_cable, "N"),
    exp("joint_reaction", "SW", "B", "FZ", w_cable * Lc_l / 2.0, "N"),
    exp("cable_force", "SW", "C1", "", H_cable, "N"),
])

# V-TENDON-001: straight prestressing tendon anchor pair.
Tt_l = 2500.0
tx, ty = 4.0, 3.0
tl = math.hypot(tx, ty)
e_t = (tx / tl, ty / tl, 0.0)
write("V-TENDON-001", "Straight prestressing tendon: equivalent equal and opposite anchor forces",
      ["F05-002"], model(
    "V-TENDON-001 straight tendon",
    [J("A", 0, 0, 0, FIX), J("B", tx, ty, 0, FIX)],
    [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
    [SEC], [{"name": "P"}],
    tendons=[{"name": "T1", "pattern": "P", "joints": ["A", "B"], "force": Tt_l}],
    cases=[{"type": "LinearStatic", "name": "P", "loads": [{"pattern": "P", "scale": 1.0}]}],
    schema=20,
), {"kind": "analytical", "source": "Straight tendon tension T along the unit chord e = (0.8, 0.6, 0) applies +T e at one anchor and -T e at the other",
    "derivation": [
        f"unit vector A->B = ({e_t[0]}, {e_t[1]}, 0); T = {Tt_l} N",
        f"joint loads on the structure: A ({Tt_l * e_t[0]}, {Tt_l * e_t[1]}, 0), B ({-Tt_l * e_t[0]}, {-Tt_l * e_t[1]}, 0)",
        "fixed anchor reactions are the opposite pair; net force and moment are zero",
    ]}, [
    exp("joint_reaction", "P", "A", "FX", -Tt_l * e_t[0], "N"),
    exp("joint_reaction", "P", "A", "FY", -Tt_l * e_t[1], "N"),
    exp("joint_reaction", "P", "B", "FX", Tt_l * e_t[0], "N"),
    exp("joint_reaction", "P", "B", "FY", Tt_l * e_t[1], "N"),
    exp("external_work", "P", "", "", 0.0, "J"),
])

# V-TENDON-002: bent tendon with an intermediate deviator joint.
Tb_l = 1000.0
pta, ptb, ptc = (0.0, 0.0, 0.0), (3.0, 0.0, 0.0), (6.0, 3.0, 0.0)
e1_tb = tuple((b - a) / math.dist(pta, ptb) for a, b in zip(pta, ptb))
e2_tb = tuple((c - b) / math.dist(ptb, ptc) for b, c in zip(ptb, ptc))
fa_tb = tuple(Tb_l * v for v in e1_tb)
fb_tb = tuple(Tb_l * (a + c) for a, c in zip(tuple(-v for v in e1_tb), e2_tb))
fc_tb = tuple(-Tb_l * v for v in e2_tb)
write("V-TENDON-002", "Bent prestressing tendon: anchor forces and deviator force at the interior joint",
      ["F05-002"], model(
    "V-TENDON-002 bent tendon",
    [J("A", *pta, FIX), J("B", *ptb, FIX), J("C", *ptc, FIX)],
    [{"name": "AB", "i": "A", "j": "B", "section": "B"},
     {"name": "BC", "i": "B", "j": "C", "section": "B"}],
    [SEC], [{"name": "P"}],
    tendons=[{"name": "T1", "pattern": "P", "joints": ["A", "B", "C"], "force": Tb_l}],
    cases=[{"type": "LinearStatic", "name": "P", "loads": [{"pattern": "P", "scale": 1.0}]}],
    schema=20,
), {"kind": "analytical", "source": "Polyline tendon tension T: anchor forces +T along each end segment, interior deviator force T(e_prev + e_next), all opposed by support reactions",
    "derivation": [
        f"A(0,0,0), B(3,0,0), C(6,3,0); e_AB = ({e1_tb[0]:.12g}, {e1_tb[1]:.12g}, 0), e_BC = ({e2_tb[0]:.12g}, {e2_tb[1]:.12g}, 0)",
        f"loads on structure: A {fa_tb}, B {fb_tb}, C {fc_tb} (N); reactions are minus those loads",
        "the three forces sum to zero and their moment about A is zero",
    ]}, [
    exp("joint_reaction", "P", "A", "FX", -fa_tb[0], "N"),
    exp("joint_reaction", "P", "A", "FY", -fa_tb[1], "N"),
    exp("joint_reaction", "P", "B", "FX", -fb_tb[0], "N"),
    exp("joint_reaction", "P", "B", "FY", -fb_tb[1], "N"),
    exp("joint_reaction", "P", "C", "FX", -fc_tb[0], "N"),
    exp("joint_reaction", "P", "C", "FY", -fc_tb[1], "N"),
])


# ---------------------------------------------------------------- time histories (decision 0051)
TH_TOL = "time-history-v1"
TH_ROWS = "history_displacement", "history_velocity", "history_acceleration"

# V-TH-001: one grounded spring-mass oscillator, modal history under a step load.
m_th = 1000.0
w_th = 2.0 * math.pi
k_th = m_th * w_th * w_th
F_th = 1000.0


def th_step(t, f=F_th, k=k_th, m=m_th, w=w_th):
    return f / k * (1.0 - math.cos(w * t)), f / k * w * math.sin(w * t), f / m * math.cos(w * t)


th1_model = model(
    "V-TH-001 modal SDOF oscillator",
    [{"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [False, True, True, True, True, True],
      "springs": [k_th, 0.0, 0.0, 0.0, 0.0, 0.0], "added_mass": [m_th, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    [], [], [{"name": "P"}],
    joint_loads=[{"pattern": "P", "joint": "A", "values": [F_th, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    materials=[{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
    time_functions=[{"name": "STEP", "points": [[0.0, 1.0]]}],
    cases=[{"type": "TimeHistory", "name": "MODAL", "dt": 0.01, "steps": 50, "method": "modal",
            "modes": 1, "modal_damping": 0.0, "loads": [{"pattern": "P", "scale": 1.0}],
            "load_function": "STEP"}],
    schema=21,
)
th1_rows = []
for step_th in (12, 25, 37):
    t_th = step_th * 0.01
    u_th, v_th, a_th = th_step(t_th)
    th1_rows += [
        exp("history_displacement", "MODAL", "A", "UX", u_th, "m", step=step_th),
        exp("history_velocity", "MODAL", "A", "UX", v_th, "m/s", step=step_th),
    ]
    if step_th != 25:  # at quarter period the exact acceleration is zero
        th1_rows.append(exp("history_acceleration", "MODAL", "A", "UX", a_th, "m/s^2", step=step_th))
u_end, _, _ = th_step(0.5)
th1_rows.append(exp("joint_displacement", "MODAL", "A", "UX", u_end, "m"))
write("V-TH-001", "Modal history of a 1-DOF spring-mass oscillator under a step load against the closed form",
      ["F11-001"], th1_model,
      {"kind": "analytical",
       "source": "Undamped 1-DOF step response u = F/k (1 - cos(w t)), v = F/k w sin(w t), a = F/m cos(w t)",
       "derivation": [
           f"m = {m_th} kg, k = m (2 pi)^2 = {k_th:.12g} N/m, w = 2 pi rad/s, F = {F_th} N; a modal history with one mode and Newmark average acceleration at dt = 0.01 s",
           "the expected values are the continuous closed form; the time-history tolerance bounds the O(dt^2) Newmark discretization error at the sampled steps",
       ]}, th1_rows, tol=TH_TOL)

# V-TH-002: direct integration (Newmark undamped/damped with Rayleigh stiffness damping, and HHT).
zeta_th = 0.05
a1_th = 2.0 * zeta_th / w_th
wd_th = w_th * math.sqrt(1.0 - zeta_th * zeta_th)


def th_damped(t, f=F_th, k=k_th, m=m_th, w=w_th, z=zeta_th, wd=wd_th, a1=a1_th):
    e = math.exp(-z * w * t)
    root = math.sqrt(1.0 - z * z)
    u = f / k * (1.0 - e * (math.cos(wd * t) + z / root * math.sin(wd * t)))
    v = f / k * e * (w / root) * math.sin(wd * t)
    a = (f - k * u - a1 * k * v) / m
    return u, v, a


th2_cases = [
    {"type": "TimeHistory", "name": "UNDAMPED", "dt": 0.01, "steps": 50, "method": "direct",
     "integrator": {"kind": "Newmark", "gamma": 0.5, "beta": 0.25},
     "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP"},
    {"type": "TimeHistory", "name": "NEWMARK", "dt": 0.01, "steps": 50, "method": "direct",
     "integrator": {"kind": "Newmark", "gamma": 0.5, "beta": 0.25},
     "damping": {"mass": 0.0, "stiffness": a1_th},
     "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP"},
    {"type": "TimeHistory", "name": "HHT", "dt": 0.01, "steps": 50, "method": "direct",
     "integrator": {"kind": "Hht", "alpha": -0.02},
     "damping": {"mass": 0.0, "stiffness": a1_th},
     "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP"},
]
th2_model = json.loads(json.dumps(th1_model))
th2_model["title"] = "V-TH-002 direct linear SDOF oscillator"
th2_model["load_cases"] = th2_cases
th2_rows = []
for case_name, damped in (("UNDAMPED", False), ("NEWMARK", True), ("HHT", True)):
    for step_th in (10, 30):
        t_th = step_th * 0.01
        u_th, v_th, a_th = th_damped(t_th) if damped else th_step(t_th)
        th2_rows += [
            exp("history_displacement", case_name, "A", "UX", u_th, "m", step=step_th),
            exp("history_velocity", case_name, "A", "UX", v_th, "m/s", step=step_th),
            exp("history_acceleration", case_name, "A", "UX", a_th, "m/s^2", step=step_th),
        ]
write("V-TH-002", "Direct linear history: Newmark undamped and damped with Rayleigh stiffness damping, and HHT",
      ["F11-002"], th2_model,
      {"kind": "analytical",
       "source": "Undamped step response and underdamped 1-DOF step response with zeta = a1 w/2 = 0.05",
       "derivation": [
           f"Rayleigh C = a1 K with a1 = 2 zeta / w = {a1_th:.12g} s gives zeta = {zeta_th}; wd = w sqrt(1-zeta^2) = {wd_th:.12g} rad/s",
           "u = F/k [1 - e^{-zeta w t}(cos(wd t) + zeta/sqrt(1-zeta^2) sin(wd t))], v = F/k e^{-zeta w t} (w/sqrt(1-zeta^2)) sin(wd t), a = (F - k u - a1 k v)/m",
           "Newmark average acceleration and HHT alpha = -0.02 at dt = 0.01 s; the time-history tolerance bounds their discretization error against the closed form",
       ]}, th2_rows, tol=TH_TOL)

# V-TH-003: two coupled oscillators, modal and direct histories against the closed form.
m2_th = 1000.0
w1_2 = 2.0 * math.pi
w2_2 = 4.0 * math.pi
kg_2 = m2_th * w1_2 * w1_2
kl_2 = 0.5 * m2_th * (w2_2 * w2_2 - w1_2 * w1_2)
F2_th = 1000.0


def th_two_dof(t, joint):
    c1, s1 = math.cos(w1_2 * t), math.sin(w1_2 * t)
    c2, s2 = math.cos(w2_2 * t), math.sin(w2_2 * t)
    scale = F2_th / (2.0 * m2_th)
    u = scale * ((1.0 - c1) / w1_2**2 + (1.0 - c2) / w2_2**2)
    v = scale * (s1 / w1_2 + s2 / w2_2)
    a = scale * (c1 + c2)
    if joint == "B":
        u = scale * ((1.0 - c1) / w1_2**2 - (1.0 - c2) / w2_2**2)
        v = scale * (s1 / w1_2 - s2 / w2_2)
        a = scale * (c1 - c2)
    return u, v, a


th3_model = model(
    "V-TH-003 two coupled oscillators",
    [{"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [False, True, True, True, True, True],
      "springs": [kg_2, 0.0, 0.0, 0.0, 0.0, 0.0], "added_mass": [m2_th, 0.0, 0.0, 0.0, 0.0, 0.0]},
     {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0, "restraint": [False, True, True, True, True, True],
      "springs": [kg_2, 0.0, 0.0, 0.0, 0.0, 0.0], "added_mass": [m2_th, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    [], [], [{"name": "P"}],
    joint_loads=[{"pattern": "P", "joint": "A", "values": [F2_th, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    materials=[{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
    links=[{"name": "L", "i": "A", "j": "B", "components": [
        {"component": "UX", "law": {"kind": "Elastic", "stiffness": kl_2}}]}],
    time_functions=[{"name": "STEP", "points": [[0.0, 1.0]]}],
    cases=[
        {"type": "TimeHistory", "name": "MODAL2", "dt": 0.005, "steps": 100, "method": "modal",
         "modes": 2, "modal_damping": 0.0, "loads": [{"pattern": "P", "scale": 1.0}],
         "load_function": "STEP"},
        {"type": "TimeHistory", "name": "DIRECT2", "dt": 0.005, "steps": 100, "method": "direct",
         "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP"},
    ],
    schema=21,
)
th3_rows = []
for case_name in ("MODAL2", "DIRECT2"):
    for step_th in (25, 75):
        t_th = step_th * 0.005
        for joint_th in ("A", "B"):
            u_th, v_th, a_th = th_two_dof(t_th, joint_th)
            th3_rows += [
                exp("history_displacement", case_name, joint_th, "UX", u_th, "m", step=step_th),
                exp("history_velocity", case_name, joint_th, "UX", v_th, "m/s", step=step_th),
                exp("history_acceleration", case_name, joint_th, "UX", a_th, "m/s^2", step=step_th),
            ]
write("V-TH-003", "Two coupled oscillators: modal and direct time histories against modal superposition",
      ["F11-001", "F11-002"], th3_model,
      {"kind": "analytical",
       "source": "Two equal masses with grounded springs and a coupler: modes (1,1) and (1,-1), w1 = 2 pi and w2 = 4 pi rad/s",
       "derivation": [
           f"kg = m w1^2 = {kg_2:.12g} N/m, kl = m (w2^2 - w1^2)/2 = {kl_2:.12g} N/m; modal force p_i = F/sqrt(2m) for i = 1, 2",
           "u_A = F/(2m)[(1-cos w1 t)/w1^2 + (1-cos w2 t)/w2^2], u_B = F/(2m)[(1-cos w1 t)/w1^2 - (1-cos w2 t)/w2^2], and their time derivatives",
           "modal history (two modes) and direct Newmark average acceleration at dt = 0.005 s; the time-history tolerance bounds the integrator error",
       ]}, th3_rows, tol=TH_TOL)

# V-TH-004: uniform base acceleration on a 1-DOF oscillator, direct and modal.
ag_th = 3.0
th4_model = model(
    "V-TH-004 base acceleration SDOF",
    [{"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [False, True, True, True, True, True],
      "springs": [k_th, 0.0, 0.0, 0.0, 0.0, 0.0], "added_mass": [m_th, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    [], [], [],
    materials=[{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
    time_functions=[{"name": "AG", "points": [[0.0, ag_th]]}],
    cases=[
        {"type": "TimeHistory", "name": "BASE_DIRECT", "dt": 0.01, "steps": 50, "method": "direct",
         "loads": [], "ground_acceleration": {"axis": "X", "function": "AG"}},
        {"type": "TimeHistory", "name": "BASE_MODAL", "dt": 0.01, "steps": 50, "method": "modal",
         "modes": 1, "modal_damping": 0.0, "loads": [],
         "ground_acceleration": {"axis": "X", "function": "AG"}},
    ],
    schema=21,
)
th4_rows = []
for case_name in ("BASE_DIRECT", "BASE_MODAL"):
    for step_th in (10, 30):
        t_th = step_th * 0.01
        u_rel = -ag_th / w_th**2 * (1.0 - math.cos(w_th * t_th))
        v_rel = -ag_th / w_th * math.sin(w_th * t_th)
        a_rel = -ag_th * math.cos(w_th * t_th)
        th4_rows += [
            exp("history_displacement", case_name, "A", "UX", u_rel, "m", step=step_th),
            exp("history_velocity", case_name, "A", "UX", v_rel, "m/s", step=step_th),
            exp("history_acceleration", case_name, "A", "UX", a_rel, "m/s^2", step=step_th),
        ]
write("V-TH-004", "Uniform base acceleration: direct and modal histories of a 1-DOF oscillator relative to the ground",
      ["F11-004", "F11-002", "F11-001"], th4_model,
      {"kind": "analytical",
       "source": "Relative-coordinate oscillator under uniform ground acceleration: u = -ag/w^2 (1 - cos(w t)), v = -ag/w sin(w t), a = -ag cos(w t)",
       "derivation": [
           f"m ü + k u = -m ag with m = {m_th} kg, k = {k_th:.12g} N/m, w = 2 pi rad/s and a constant ground acceleration ag = {ag_th} m/s^2",
           "history displacement, velocity and acceleration are the relative-coordinate response of the free joint UX; supports stay at zero relative motion",
       ]}, th4_rows, tol=TH_TOL)

# V-TH-005: multi-support excitation through two links with different support movements.
k1_ms, k2_ms, m_ms, p0_ms = 2e5, 1e5, 1000.0, 0.01
w_ms = math.sqrt((k1_ms + k2_ms) / m_ms)


def th_multi(t):
    amp = (k1_ms * p0_ms + k2_ms * (-p0_ms)) / (k1_ms + k2_ms)
    return amp * (1.0 - math.cos(w_ms * t)), amp * w_ms * math.sin(w_ms * t), amp * w_ms * w_ms * math.cos(w_ms * t)


th5_model = model(
    "V-TH-005 multi-support links",
    [{"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": FIX},
     {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0, "restraint": [False, True, True, True, True, True],
      "added_mass": [m_ms, 0.0, 0.0, 0.0, 0.0, 0.0]},
     {"name": "C", "x": 2.0, "y": 0.0, "z": 0.0, "restraint": FIX}],
    [], [], [],
    materials=[{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
    links=[
        {"name": "L1", "i": "A", "j": "B", "components": [
            {"component": "UX", "law": {"kind": "Elastic", "stiffness": k1_ms}}]},
        {"name": "L2", "i": "B", "j": "C", "components": [
            {"component": "UX", "law": {"kind": "Elastic", "stiffness": k2_ms}}]},
    ],
    time_functions=[{"name": "PA", "points": [[0.0, p0_ms]]},
                    {"name": "PC", "points": [[0.0, -p0_ms]]}],
    cases=[{"type": "TimeHistory", "name": "MS", "dt": 0.001, "steps": 200, "method": "direct",
            "loads": [],
            "support_motions": [{"joint": "A", "component": "UX", "function": "PA"},
                                {"joint": "C", "component": "UX", "function": "PC"}]}],
    schema=21,
)
th5_rows = []
for step_th in (100, 200):
    t_th = step_th * 0.001
    u_ms, v_ms, a_ms = th_multi(t_th)
    th5_rows += [
        exp("history_displacement", "MS", "B", "UX", u_ms, "m", step=step_th),
        exp("history_velocity", "MS", "B", "UX", v_ms, "m/s", step=step_th),
        exp("history_acceleration", "MS", "B", "UX", a_ms, "m/s^2", step=step_th),
    ]
th5_rows += [
    exp("history_displacement", "MS", "A", "UX", p0_ms, "m", step=100),
    exp("history_displacement", "MS", "C", "UX", -p0_ms, "m", step=100),
    exp("joint_displacement", "MS", "B", "UX", th_multi(0.2)[0], "m"),
]
write("V-TH-005", "Multi-support excitation: two supports moving oppositely through two elastic links",
      ["F11-004"], th5_model,
      {"kind": "analytical",
       "source": "Free joint B with mass m between two prescribed supports through links k1 and k2: m u'' + (k1+k2) u = k1 pA(t) + k2 pC(t)",
       "derivation": [
           f"k1 = {k1_ms} N/m, k2 = {k2_ms} N/m, m = {m_ms} kg, pA = {p0_ms} m and pC = {-p0_ms} m (step at t = 0)",
           f"w = sqrt((k1+k2)/m) = {w_ms:.12g} rad/s; static displacement (k1 pA + k2 pC)/(k1+k2) = {(k1_ms * p0_ms + k2_ms * (-p0_ms)) / (k1_ms + k2_ms):.12g} m",
           "u_B = amplitude (1 - cos(w t)), v_B = amplitude w sin(w t), a_B = amplitude w^2 cos(w t); prescribed support histories are held constant",
       ]}, th5_rows, tol=TH_TOL)

# V-TH-006: nonlinear direct history of a fiber bar with a perfect plastic law.
L_nl, A_nl, fy_nl, m_nl = 2.0, 0.001, 250e6, 1000.0
k_nl = E * A_nl / L_nl
Fy_nl = fy_nl * A_nl
F_nl = 1.5 * Fy_nl
w_nl = math.sqrt(k_nl / m_nl)
uy_nl = Fy_nl / k_nl
t1_nl = math.acos(1.0 - Fy_nl / F_nl) / w_nl
v1_nl = w_nl * math.sqrt((F_nl / k_nl) ** 2 - (F_nl / k_nl - uy_nl) ** 2)
fib_th = [{"area": A_nl / 4.0, "y": y, "z": z} for y in (-0.02, 0.02) for z in (-0.02, 0.02)]


def th_nl(t):
    if t <= t1_nl:
        return th_step(t, f=F_nl, k=k_nl, m=m_nl, w=w_nl)
    tau = t - t1_nl
    a = (F_nl - Fy_nl) / m_nl
    u = uy_nl + v1_nl * tau + 0.5 * a * tau * tau
    v = v1_nl + a * tau
    return u, v, a


th6_model = model(
    "V-TH-006 nonlinear fiber bar",
    [J("1", 0.0, 0.0, 0.0, FIX),
     J("2", L_nl, 0.0, 0.0, [False, True, True, True, True, True])],
    [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
    [{"name": "B", "material": "S", "j": 1e-6, "fibers": fib_th}],
    [{"name": "P"}],
    joint_loads=[{"pattern": "P", "joint": "2", "values": [F_nl, 0.0, 0.0, 0.0, 0.0, 0.0]}],
    materials=[{"name": "S", "e": E, "nu": NU, "unit_weight": 0.0,
                "nonlinear": {"kind": "Bilinear", "yield_stress": fy_nl, "hardening": 0.0}}],
    time_functions=[{"name": "STEP", "points": [[0.0, 1.0]]}],
    cases=[{"type": "TimeHistory", "name": "NL", "dt": 0.0001, "steps": 60, "method": "direct",
            "integrator": {"kind": "Newmark", "gamma": 0.5, "beta": 0.25},
            "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP",
            "max_iterations": 50, "tolerance": 1e-10}],
    schema=21,
)
# The material nonlinearity needs a fiber state with zero added mass; assign the tip mass explicitly.
for joint in th6_model["joints"]:
    if joint["name"] == "2":
        joint["added_mass"] = [m_nl, 0.0, 0.0, 0.0, 0.0, 0.0]
th6_rows = []
for step_th in (30, 45, 60):
    t_th = step_th * 0.0001
    u_th, v_th, a_th = th_nl(t_th)
    th6_rows += [
        exp("history_displacement", "NL", "2", "UX", u_th, "m", step=step_th),
        exp("history_velocity", "NL", "2", "UX", v_th, "m/s", step=step_th),
        exp("history_acceleration", "NL", "2", "UX", a_th, "m/s^2", step=step_th),
    ]
u_nl_end, _, _ = th_nl(0.006)
th6_rows += [
    exp("joint_displacement", "NL", "2", "UX", u_nl_end, "m"),
    exp("joint_reaction", "NL", "1", "FX", -Fy_nl, "N"),
]
write("V-TH-006", "Nonlinear direct history: elastic-perfectly plastic fiber bar under a step load",
      ["F11-003", "F12-001"], th6_model,
      {"kind": "analytical",
       "source": "1-DOF elastic-perfectly plastic fiber bar under a step force F > Fy: elastic oscillator until yield, then constant acceleration (F - Fy)/m",
       "derivation": [
           f"E = {E:.12g} Pa, A = {A_nl} m^2, L = {L_nl} m, k = EA/L = {k_nl:.12g} N/m, m = {m_nl} kg, fy = {fy_nl:.12g} Pa, Fy = fy A = {Fy_nl:.12g} N, F = {F_nl:.12g} N",
           f"yield displacement uy = Fy/k = {uy_nl:.12g} m; w = sqrt(k/m) = {w_nl:.12g} rad/s; t1 = acos(1 - Fy/F)/w = {t1_nl:.12g} s; v1 = w sqrt((F/k)^2 - (F/k - uy)^2) = {v1_nl:.12g} m/s",
           f"t <= t1: elastic step response; t > t1: u = uy + v1 (t-t1) + 0.5 (F-Fy)/m (t-t1)^2, v = v1 + (F-Fy)/m (t-t1), a = (F-Fy)/m = {(F_nl - Fy_nl) / m_nl:.12g} m/s^2",
           "Newmark average acceleration at dt = 1e-4 s with Newton residual tolerance 1e-10; final bar force is Fy = 250 kN, so the fixed-end reaction is -Fy",
       ]}, th6_rows, tol=TH_TOL)

print("cases written to", ROOT)
