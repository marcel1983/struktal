"""Solves a Struktal model with Pynite. External reference only (decision 0013).

Pynite has Y up and Struktal Z up, so the model is rotated about X by a proper
rotation: (x, y, z) -> (x, z, -y). Translations and rotations transform alike, and
Pynite's local y, z then coincide with Struktal's 2, 3 up to a half turn on vertical
members, which does not change any inertia.
"""
import importlib.metadata
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from Pynite import FEModel3D  # noqa: E402

from common import Unsupported, case_loads, main  # noqa: E402


def to_pynite(v):
    return [v[0], v[2], -v[1]]


def from_pynite(v):
    return [v[0], -v[2], v[1]]


def check_supported(m, loads, pushover=False):
    for mat in m["materials"]:
        if mat.get("nonlinear") is not None:
            raise Unsupported(f"material {mat['name']}: nonlinear materials are not translated for Pynite")
    if m.get("constraints"):
        raise Unsupported("no general constraints")
    for j in m["joints"]:
        if any(j["springs"][d] > 0.0 and loads["imposed"].get(j["name"], [0.0] * 6)[d] != 0.0 for d in range(6)):
            raise Unsupported(f"joint {j['name']}: no moving grounded spring end")
    for fr in m["frames"]:
        if any(fr["off_i"]) or any(fr["off_j"]):
            raise Unsupported(f"frame {fr['name']}: no end offsets")
        if fr["sec"]["as2"] > 0 or fr["sec"]["as3"] > 0:
            raise Unsupported(f"frame {fr['name']}: no shear deformation")
        if fr["rel_has_springs"]:
            raise Unsupported(f"frame {fr['name']}: no partial fixity")
        if loads["frames"][fr["name"]]["moment_segments"]:
            raise Unsupported(f"frame {fr['name']}: no distributed moments")
    if pushover:
        if loads["imposed"]:
            raise Unsupported("pushover with imposed displacements")
        if any(fr.get("tension_only") or fr.get("compression_only") or fr.get("load_only") for fr in m["frames"]):
            raise Unsupported("pushover with tension/compression-only or load-only frames")
        for fr in m["frames"]:
            if any(fr["rel_i"]) or any(fr["rel_j"]):
                raise Unsupported(f"frame {fr['name']}: pushover with end releases")
            if fr["sec"].get("fibers") is not None:
                raise Unsupported(f"frame {fr['name']}: pushover with fiber sections")
        if m.get("areas"):
            raise Unsupported("pushover with area elements")


def build_model(m, loads, label="Case 1", steel=False):
    f = FEModel3D()
    for j in m["joints"]:
        f.add_node(j["name"], *to_pynite(j["xyz"]))
    material_fy = {}
    if steel:
        for fr in m["frames"]:
            plastic = fr["sec"].get("plastic")
            if not plastic:
                continue
            fy = plastic["yield_stress"]
            mat = fr["sec"]["material"]
            if mat in material_fy and abs(material_fy[mat] - fy) > 1e-9 * max(abs(fy), 1.0):
                raise Unsupported(f"material {mat}: sections with different yield stresses")
            material_fy[mat] = fy
    for mat in m["materials"]:
        f.add_material(
            mat["name"], mat["e"], mat["g"], mat["nu"], 0.0,
            fy=material_fy.get(mat["name"]) if steel else None,
        )
    for s in m["sections"]:
        if steel and s.get("plastic"):
            p = s["plastic"]
            f.add_steel_section(
                s["name"], s["area"], s["i22"], s["i33"], s["j"], p["z22"], p["z33"], s["material"],
            )
        else:
            f.add_section(s["name"], s["area"], s["i22"], s["i33"], s["j"])
    nonlinear_tc = any(fr.get("tension_only") or fr.get("compression_only") for fr in m["frames"])
    if m.get("_pdelta"):
        raise Unsupported("P-Delta is not translated for Pynite")
    for fr in m["frames"]:
        f.add_member(
            fr["name"], fr["i"], fr["j"], fr["mat"]["name"], fr["section"],
            rotation=fr.get("angle_deg", 0.0),
            tension_only=bool(fr.get("tension_only", False)),
            comp_only=bool(fr.get("compression_only", False)),
        )
        if any(fr["rel_i"]) or any(fr["rel_j"]):
            f.def_releases(fr["name"], *fr["rel_i"], *fr["rel_j"])
    for a in m.get("areas", []):
        if a["sec"].get("bending_thickness") is not None:
            raise Unsupported(f"area {a['name']}: a separate bending thickness")
        if len(a["joints"]) != 4:
            raise Unsupported(f"area {a['name']}: this engine has no three-node shell")
        f.add_quad(a["name"], *a["joints"], a["sec"]["thickness"], a["sec"]["material"])
    dirs = ["DX", "DY", "DZ", "RX", "RY", "RZ"]
    for j in m["joints"]:
        r = j["restraint"]
        # The rotation is a permutation with a sign, so booleans just permute.
        f.def_support(j["name"], r[0], r[2], r[1], r[3], r[5], r[4])
        k = j["springs"]
        for d, v in enumerate([k[0], k[2], k[1], k[3], k[5], k[4]]):
            if v > 0.0:
                f.def_support_spring(j["name"], dirs[d], v)
    for name, vals in loads["imposed"].items():
        t, w = to_pynite(vals[:3]), to_pynite(vals[3:])
        for d, v in enumerate(t + w):
            if v != 0.0:
                f.def_node_disp(name, dirs[d], v)
    for name, vals in loads["joints"].items():
        t, w = to_pynite(vals[:3]), to_pynite(vals[3:])
        for label_dir, v in zip(["FX", "FY", "FZ", "MX", "MY", "MZ"], t + w):
            if v != 0.0:
                f.add_node_load(name, label_dir, v, label)
    for fr in m["frames"]:
        span = loads["frames"][fr["name"]]
        for label_dir, v in zip(["FX", "FY", "FZ"], to_pynite(span["uniform"])):
            if v != 0.0:
                f.add_member_dist_load(fr["name"], label_dir, v, v, case=label)
        for rel, g in span["points"]:
            for label_dir, v in zip(["FX", "FY", "FZ"], to_pynite(g)):
                if v != 0.0:
                    f.add_member_pt_load(fr["name"], label_dir, v, rel * fr["length"], case=label)
        for start, end, w1, w2 in span["segments"]:
            for label_dir, a, b in zip(["FX", "FY", "FZ"], to_pynite(w1), to_pynite(w2)):
                if a != 0.0 or b != 0.0:
                    f.add_member_dist_load(fr["name"], label_dir, a, b, start * fr["length"], end * fr["length"], case=label)
        for rel, g in span["moments"]:
            for label_dir, v in zip(["MX", "MY", "MZ"], to_pynite(g)):
                if v != 0.0:
                    f.add_member_pt_load(fr["name"], label_dir, v, rel * fr["length"], case=label)
    return f, nonlinear_tc


def collect_joints(m, f, combo):
    out = {}
    for j in m["joints"]:
        n = f.nodes[j["name"]]
        disp = from_pynite([n.DX[combo], n.DY[combo], n.DZ[combo]]) + from_pynite([n.RX[combo], n.RY[combo], n.RZ[combo]])
        reaction = from_pynite([n.RxnFX[combo], n.RxnFY[combo], n.RxnFZ[combo]]) + from_pynite(
            [n.RxnMX[combo], n.RxnMY[combo], n.RxnMZ[combo]]
        )
        for d in range(6):
            if j["springs"][d] > 0.0:
                reaction[d] = -j["springs"][d] * disp[d]
        out[j["name"]] = {"disp": disp, "reaction": reaction}
    return out


def solve_case(m, loads):
    check_supported(m, loads)
    f, nonlinear_tc = build_model(m, loads)
    if nonlinear_tc:
        f.analyze(check_stability=True)
    else:
        f.analyze_linear(check_stability=True)
    return collect_joints(m, f, "Combo 1")


def solve_pushover(m, case):
    pre_loads = case_loads(m, {"loads": case.get("preload", [])}, automatic=True)
    push_loads = case_loads(m, {"loads": case.get("push", [])}, automatic=True)
    check_supported(m, pre_loads, pushover=True)
    check_supported(m, push_loads, pushover=True)
    m["_pdelta"] = False
    f, _ = build_model(m, pre_loads, label="PRE", steel=True)
    for name, vals in push_loads["joints"].items():
        t, w = to_pynite(vals[:3]), to_pynite(vals[3:])
        for label_dir, v in zip(["FX", "FY", "FZ", "MX", "MY", "MZ"], t + w):
            if v != 0.0:
                f.add_node_load(name, label_dir, v, "PUSH")
    for fr in m["frames"]:
        span = push_loads["frames"][fr["name"]]
        for label_dir, v in zip(["FX", "FY", "FZ"], to_pynite(span["uniform"])):
            if v != 0.0:
                f.add_member_dist_load(fr["name"], label_dir, v, v, case="PUSH")
        for rel, g in span["points"]:
            for label_dir, v in zip(["FX", "FY", "FZ"], to_pynite(g)):
                if v != 0.0:
                    f.add_member_pt_load(fr["name"], label_dir, v, rel * fr["length"], case="PUSH")
        for start, end, w1, w2 in span["segments"]:
            for label_dir, a, b in zip(["FX", "FY", "FZ"], to_pynite(w1), to_pynite(w2)):
                if a != 0.0 or b != 0.0:
                    f.add_member_dist_load(fr["name"], label_dir, a, b, start * fr["length"], end * fr["length"], case="PUSH")
        for rel, g in span["moments"]:
            for label_dir, v in zip(["MX", "MY", "MZ"], to_pynite(g)):
                if v != 0.0:
                    f.add_member_pt_load(fr["name"], label_dir, v, rel * fr["length"], case="PUSH")
    steps = max(1, int(case.get("steps", 10)))
    f.add_load_combo("PO", {"PRE": 1.0})
    f.add_load_combo("STEP", {"PUSH": 1.0 / steps})
    f.analyze_pushover(
        push_combo="STEP",
        max_iter=int(case.get("max_iterations", 30)),
        mechanism_tol=float(case.get("mechanism_tol", 1e-3)),
        P_Delta=False,
    )
    state = f.pushover_results("PO")
    return {
        "joints": collect_joints(m, f, "PO"),
        "load_factor": float(state["load_factor"]),
        "pushover_status": state["status"],
        "hinge_events": [
            {"member": str(e["member"]), "end": e["end"], "event": e["event"], "load_factor": float(e["load_factor"])}
            for e in state["hinge_events"]
        ],
    }


if __name__ == "__main__":
    main("Pynite", importlib.metadata.version("PyNiteFEA"), solve_case, solve_pushover=solve_pushover)
