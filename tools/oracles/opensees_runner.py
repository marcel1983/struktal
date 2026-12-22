"""Solves a Struktal model with OpenSeesPy. External reference only: no OpenSees code
is used by the engine. Needs Python 3.12 with openseespy 3.8 (decision 0013).

The shell element is selectable, because MITC4 is what Struktal uses and agreeing
with it says little. `STRUKTAL_OPENSEES_SHELL=dkgq` asks for the DKG family
(ShellDKGQ / ShellDKGT), a different formulation. Measured on the bundled cases
(decisión 0036): DKGQ is not better, it is a diagnostic.

    case                MITC4                    DKGQ
    V-SHELL-001 TEN     match (174)              DIFF 35/174, spurious MZ = 6.5e3
    V-SHELL-001 BEN     match (174)              match (174)
    V-SHELL-002 LC1     FORM-DIFF 38/129         FORM-DIFF 14/129 (RZ)
    V-SHELL-003 LC1     FORM-DIFF 338/1131       FORM-DIFF 365/1131
    V-TRI-001 TEN       DIFF 35/334, spurious MZ DIFF 35/334, spurious MZ
    V-TRI-001 BEN       match (334)              match (334)
    V-TRI-001 MIX       DIFF 35/334, spurious MZ DIFF 35/334, spurious MZ
    V-TRI-001 Q         match (334)              match (334)
    V-PLANE-001 LC1     match (28)               DIFF 12/28, RZ = 2.4e10

Both families produce the same spurious MZ at the triangle corners of V-TRI-001,
so that one is the drilling of OpenSees' triangle, not the shell family.
V-PLANE-001 is plane stress with 2 dof per joint (decision 0040): DKGQ has no
drilling stiffness, so the rotation that Struktal holds runs away in the engine
and drags the corner reactions with it, while MITC4 keeps it finite.
Axisymmetric areas are refused by `common` before this runner sees them.
"""
import importlib.metadata
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import openseespy.opensees as ops  # noqa: E402

from common import Unsupported, case_loads, combine_modes, dot, empty_loads, lumped_mass, main, spectrum_acceleration  # noqa: E402

# Shell element per family, as (quadrilateral, triangle). MITC4 is what Struktal
# uses, so it is the default only for continuity with earlier comparisons; the
# DKG family is a different formulation and the honest second opinion.
SHELLS = {
    "mitc4": ("ShellMITC4", "ASDShellT3"),
    "dkgq": ("ShellDKGQ", "ShellDKGT"),
}
SHELL_FAMILY = os.environ.get("STRUKTAL_OPENSEES_SHELL") or "mitc4"
if SHELL_FAMILY not in SHELLS:
    raise SystemExit(f"STRUKTAL_OPENSEES_SHELL must be one of {', '.join(SHELLS)}")


def is_link(fr):
    """Both ends pinned in bending and torsion released at one: only axial force,
    exactly a truss, whatever its shear areas (its span loads go to the ends)."""
    ri, rj = fr["rel_i"], fr["rel_j"]
    return (all(ri[4:]) and all(rj[4:]) and (ri[3] or rj[3]) and not any(ri[:3]) and not any(rj[:3])
            and not fr["rel_has_springs"])


def to_ends(fr, span):
    """Span loads of a pinned bar as simple-span reactions at its ends, global."""
    if span["segments"] or span["moments"] or span["moment_segments"]:
        raise Unsupported(f"frame {fr['orig']}: only uniform and point loads on a pinned bar")
    ends = [[0.0] * 3, [0.0] * 3]
    for k in range(3):
        ends[0][k] += span["uniform"][k] * fr["length"] / 2
        ends[1][k] += span["uniform"][k] * fr["length"] / 2
        for rel, g in span["points"]:
            ends[0][k] += g[k] * (1 - rel)
            ends[1][k] += g[k] * rel
    return ends


def check_supported(m):
    for mat in m["materials"]:
        kind = mat.get("nonlinear", {}).get("kind")
        if kind == "AsymmetricElastic":
            raise Unsupported(f"material {mat['name']}: OOFEM isoasymm1d asymmetric elastic is not translated to OpenSees")
        if kind == "Mazars":
            raise Unsupported(f"material {mat['name']}: OOFEM Mazars damage is not translated to OpenSees")
    if m.get("cables"):
        raise Unsupported("taut cable elements with transverse pretension stiffness are not translated to OpenSees")
    for link in m.get("links", []):
        for comp in link["components"]:
            kind = comp["law"]["kind"]
            if kind in ("Gap", "Hook"):
                raise Unsupported(f"link {link['name']}: {kind} contact law is not translated to OpenSees")
    for fr in m["frames"]:
        if fr.get("tension_only") or fr.get("compression_only"):
            raise Unsupported(f"frame {fr['orig']}: tension/compression-only is compared with Pynite, not translated to OpenSees")
        if is_link(fr):
            if any(fr["off_i"]) or any(fr["off_j"]):
                raise Unsupported(f"frame {fr['orig']}: a pinned bar with offsets")
            continue
        moment_only = not any(fr["rel_i"][:4]) and not any(fr["rel_j"][:4])
        if fr["rel_has_springs"] or not moment_only:
            raise Unsupported(f"frame {fr['name']}: only full M2/M3 releases map to elasticBeamColumn")
        s = fr["sec"]
        if (s["as2"] > 0) != (s["as3"] > 0):
            raise Unsupported(f"frame {fr['name']}: ElasticTimoshenkoBeam needs both shear areas")
        if s["as2"] > 0 and (any(fr["rel_i"]) or any(fr["rel_j"])):
            raise Unsupported(f"frame {fr['name']}: ElasticTimoshenkoBeam has no releases")
        if s["as2"] > 0 and (any(fr["off_i"]) or any(fr["off_j"])):
            # Its transformation has no offset terms: the offset shortens the
            # element, with no rigid arm. Probed: MY = -P L instead of -P (L + a).
            raise Unsupported(f"frame {fr['name']}: ElasticTimoshenkoBeam ignores the arm of joint offsets")


def eigen(m, modes):
    """Eigenvalues and joint vectors with the lumped masses of common.lumped_mass."""
    lumped = lumped_mass(m)
    solve_case(m, empty_loads(m))
    tags = {j["name"]: k + 1 for k, j in enumerate(m["joints"])}
    for name, mass in lumped.items():
        if any(mass):
            ops.mass(tags[name], *mass)
    with_mass = sum(1 for j in m["joints"] for d in range(6) if lumped[j["name"]][d] > 0 and not j["restraint"][d])
    values = ops.eigen("-fullGenLapack", min(modes, with_mass))
    vectors = [{j["name"]: list(ops.nodeEigenvector(tags[j["name"]], k + 1)) for j in m["joints"]} for k in range(len(values))]
    return values, vectors


def solve_modes(m, modes):
    return [2 * math.pi / math.sqrt(v) for v in eigen(m, modes)[0]]


def solve_spectrum(m, case):
    """Each mode as the static response to its inertia forces M phi Gamma Sa, which
    gives phi Gamma Sa / w^2 and its reactions; then SRSS or CQC."""
    modal = next(c for c in m["load_cases"] if c["name"] == case["modal_case"])
    function = next(f for f in m["response_spectra"] if f["name"] == case["function"])
    values, vectors = eigen(m, modal["modes"])
    lumped = lumped_mass(m)
    d = "XYZ".index(case["direction"])
    per_mode, omegas = [], []
    for value, phi in zip(values, vectors):
        w = math.sqrt(value)
        omegas.append(w)
        norm = sum(lumped[n][k] * phi[n][k] ** 2 for n in phi for k in range(6))
        gamma = sum(lumped[n][d] * phi[n][d] for n in phi) / norm
        sa = spectrum_acceleration(function["points"], 2 * math.pi / w) * case["scale"]
        loads = empty_loads(m)
        for n in phi:
            free = [not r for r in m["by_joint"][n]["restraint"]]
            f = [lumped[n][k] * phi[n][k] * gamma * sa if free[k] else 0.0 for k in range(6)]
            if any(f):
                loads["joints"][n] = f
        per_mode.append(solve_case(m, loads))
    return combine_modes(per_mode, omegas, case)


def _time_function_constant(m, name, what):
    tf = next((f for f in m.get("time_functions", []) if f["name"] == name), None)
    if tf is None:
        raise Unsupported(f"{what}: unknown time function {name}")
    pts = tf["points"]
    if not pts:
        raise Unsupported(f"{what}: empty time function {name}")
    val = float(pts[0][1])
    if any(abs(float(p[1]) - val) > 1e-14 * max(1.0, abs(val)) for p in pts):
        raise Unsupported(f"{what}: time function {name} is not constant; this oracle only translates constant steps")
    return val


def solve_history(m, case):
    """Linear/nonlinear time history through OpenSees Transient analysis.

    Only cases this runner can map faithfully are translated: constant step
    excitations, lumped masses with diagonal initial acceleration, no
    prescribed support motions, no non-constant time functions, and modal
    histories without modal damping and with enough modes to span the mass
    DOFs (which equals a full direct integration of the same linear system).
    """
    if case.get("support_motions"):
        raise Unsupported("time history with prescribed support motions is not translated to OpenSees")
    if case.get("method", "direct") == "modal":
        if abs(float(case.get("modal_damping", 0.05))) > 0.0:
            raise Unsupported("time history modal damping is not translated to OpenSees")
        mass = lumped_mass(m)
        mass_dofs = sum(
            1 for j in m["joints"] for d in range(6)
            if not j["restraint"][d] and mass[j["name"]][d] > 0.0
        )
        if int(case.get("modes", 1)) < mass_dofs:
            raise Unsupported("time history modal truncation is not translated to OpenSees")
    if case.get("load_function") is not None:
        _time_function_constant(m, case["load_function"], "time history load function")
    ga = case.get("ground_acceleration")
    if ga is not None:
        _time_function_constant(m, ga["function"], "time history ground acceleration")
    m["_material"] = bool(
        any(s.get("fibers") is not None for s in m["sections"])
        or any(comp["law"]["kind"] != "Elastic" for l in m.get("links", []) for comp in l["components"])
    )
    loads = case_loads(m, case)
    return solve_case(m, loads, history=case)


def solve_history_after_build(m, case, loads, tags, ground_of, ele_of, joint_loads):
    for fr in m["frames"]:
        span = loads["frames"][fr["name"]]
        if any(abs(v) > 0.0 for v in span["uniform"]) or span["points"] or span["segments"] or span["moments"] or span["moment_segments"]:
            raise Unsupported(f"time history with frame span loads on {fr['orig']} is not translated to OpenSees")
    series_tag = 1
    pattern_tag = 1
    factor = 1.0
    if case.get("load_function") is not None:
        factor = _time_function_constant(m, case["load_function"], "time history load function")
    has_loads = any(any(abs(x) > 0.0 for x in vals) for vals in joint_loads.values())
    if has_loads:
        ops.timeSeries("Constant", series_tag)
        ops.pattern("Plain", pattern_tag, series_tag)
        for name, vals in joint_loads.items():
            scaled = [factor * v for v in vals]
            if any(abs(x) > 0.0 for x in scaled):
                ops.load(tags[name], *scaled)
        series_tag += 1
        pattern_tag += 1
    ag = None
    axis = None
    if case.get("ground_acceleration") is not None:
        ga = case["ground_acceleration"]
        ag = _time_function_constant(m, ga["function"], "time history ground acceleration")
        axis = "XYZ".index(ga["axis"])
        ops.timeSeries("Constant", series_tag, "-factor", ag)
        ops.pattern("UniformExcitation", pattern_tag, axis + 1, "-accel", series_tag)
        series_tag += 1
        pattern_tag += 1

    # Lumped masses on free DOFs (added masses and element masses).
    mass = lumped_mass(m)
    for name, vals in mass.items():
        if any(v != 0.0 for v in vals):
            ops.mass(tags[name], *vals)

    damp = case.get("damping") or {}
    am = float(damp.get("mass", 0.0))
    ak = float(damp.get("stiffness", 0.0))
    if am != 0.0 or ak != 0.0:
        ops.rayleigh(am, ak, 0.0, 0.0)

    integ = case.get("integrator") or {"kind": "Newmark"}
    if integ.get("kind") == "Hht":
        # OpenSees HHT's alpha parameter is 1 + the HHT alpha used by Struktal.
        ops.integrator("HHT", 1.0 + float(integ["alpha"]))
    else:
        ops.integrator("Newmark", float(integ.get("gamma", 0.5)), float(integ.get("beta", 0.25)))
    nonlinear = bool(m.get("_material"))
    if nonlinear:
        ops.algorithm("Newton")
        ops.test("NormDispIncr", 1e-10, 100)
    else:
        ops.algorithm("Linear")
    ops.analysis("Transient")

    # Initial acceleration of free massed DOFs from f(0): external load minus
    # the uniform base inertial term. Massless DOFs start at zero acceleration.
    for j in m["joints"]:
        vals = mass[j["name"]]
        ext = joint_loads.get(j["name"], [0.0] * 6)
        for d in range(6):
            if j["restraint"][d] or vals[d] <= 0.0:
                continue
            f0 = factor * ext[d]
            if ag is not None and d == axis:
                f0 -= vals[d] * ag
            a0 = f0 / vals[d]
            if a0 != 0.0:
                ops.setNodeAccel(tags[j["name"]], d + 1, a0, "-commit")

    steps = int(case.get("steps", 0))
    dt = float(case.get("dt", 0.0))
    if steps <= 0 or dt <= 0.0:
        raise RuntimeError("time history needs positive dt and steps")
    if ops.analyze(steps, dt) != 0:
        raise RuntimeError("transient analysis failed to converge")
    ops.reactions()
    out = {}
    for j in m["joints"]:
        tag = tags[j["name"]]
        disp = list(ops.nodeDisp(tag))
        reaction = list(ops.nodeReaction(tag))
        imposed = loads["imposed"].get(j["name"], [0.0] * 6)
        for d in range(6):
            if j["springs"][d] > 0.0:
                reaction[d] = j["springs"][d] * (imposed[d] - disp[d])
        out[j["name"]] = {"disp": disp, "reaction": reaction}
    return out


def solve_case(m, loads, history=None):
    check_supported(m)
    joint_loads = {name: list(v) for name, v in loads["joints"].items()}
    for fr in m["frames"]:
        span = loads["frames"][fr["name"]]
        if is_link(fr):
            for end, f in zip((fr["i"], fr["j"]), to_ends(fr, span)):
                t = joint_loads.setdefault(end, [0.0] * 6)
                joint_loads[end] = [t[k] + (f[k] if k < 3 else 0.0) for k in range(6)]
            continue
        if fr["sec"]["as2"] > 0 and (span["points"] or span["segments"]):
            # Uniform loads work. Any other span load only prints "load type unknown"
            # and the analysis goes on without it, returning success.
            raise Unsupported(f"frame {fr['name']}: ElasticTimoshenkoBeam drops point and partial loads")
        if span["moments"] or span["moment_segments"]:
            raise Unsupported(f"frame {fr['name']}: no span moments in eleLoad")
        if any(a != b for _, _, a, b in span["segments"]):
            # Probed on elasticBeamColumn: end values are accepted and the load is lost.
            raise Unsupported(f"frame {fr['name']}: no linearly varying span loads")

    ops.wipe()
    ops.model("basic", "-ndm", 3, "-ndf", 6)
    tags = {j["name"]: k + 1 for k, j in enumerate(m["joints"])}
    for j in m["joints"]:
        ops.node(tags[j["name"]], *j["xyz"])

    # Imposed values become sp constraints: a dof cannot also carry a plain fix.
    moved = {name: [v != 0.0 for v in vals] for name, vals in loads["imposed"].items()}
    for j in m["joints"]:
        mv = moved.get(j["name"], [False] * 6)
        fix = [int(r and not x) for r, x in zip(j["restraint"], mv)]
        if any(fix):
            ops.fix(tags[j["name"]], *fix)

    next_tag = len(m["joints"]) + 1
    next_mat = 1
    next_ele = 1
    ground_of = {}
    for j in m["joints"]:
        dirs = [d for d in range(6) if j["springs"][d] > 0.0]
        if not dirs:
            continue
        ground = next_tag
        next_tag += 1
        ground_of[j["name"]] = ground
        ops.node(ground, *j["xyz"])
        mv = moved.get(j["name"], [False] * 6)
        ops.fix(ground, *[int(not (mv[d] and d in dirs)) for d in range(6)])
        mats = []
        for d in dirs:
            ops.uniaxialMaterial("Elastic", next_mat, j["springs"][d])
            mats.append(next_mat)
            next_mat += 1
        ops.element("zeroLength", next_ele, ground, tags[j["name"]], "-mat", *mats, "-dir", *[d + 1 for d in dirs], *(["-doRayleigh", 1] if history is not None else []))
        next_ele += 1

    ele_of = {}
    for link in m.get("links", []):
        mats, dirs = [], []
        for comp in link["components"]:
            law = comp["law"]
            if law["kind"] == "Elastic":
                ops.uniaxialMaterial("Elastic", next_mat, law["stiffness"])
            elif law["kind"] == "Bilinear":
                ops.uniaxialMaterial("Steel01", next_mat, law["yield_force"], law["stiffness"], law["hardening"])
            else:
                raise Unsupported(f"link {link['name']}: {law['kind']} component law is not translated to OpenSees")
            mats.append(next_mat)
            next_mat += 1
            dirs.append(["UX", "UY", "UZ", "RX", "RY", "RZ"].index(comp["component"]) + 1)
        ops.element("zeroLength", next_ele, tags[link["i"]], tags[link["j"]], "-mat", *mats, "-dir", *dirs, *(["-doRayleigh", 1] if history is not None else []))
        next_ele += 1
    transform = "Corotational" if m.get("_corotational") else ("PDelta" if m.get("_pdelta") else "Linear")
    fiber_mat_tags = {}
    fiber_sec_info = {}
    next_section = 1000
    next_integ = 1000
    for k, fr in enumerate(m["frames"]):
        s, mat = fr["sec"], fr["mat"]
        # OpenSees local z is the vecxz direction, so its y and z are Struktal's 2 and 3.
        ops.geomTransf(transform, k + 1, *fr["axes"][2], "-jntOffset", *fr["off_i"], *fr["off_j"])
        i, j = tags[fr["i"]], tags[fr["j"]]
        nonlinear_fiber = bool(m.get("_material")) and s.get("fibers") is not None
        if nonlinear_fiber:
            if fr["section"] not in fiber_sec_info:
                if mat["name"] not in fiber_mat_tags:
                    if mat.get("nonlinear") is not None:
                        law = mat["nonlinear"]
                        if law["kind"] in ("Bilinear", "ElasticPerfectlyPlastic"):
                            hardening = law.get("hardening", 0.0)
                            ops.uniaxialMaterial("Steel01", next_mat, law["yield_stress"], mat["e"], hardening)
                        elif law["kind"] == "Concrete":
                            # Concrete02 takes negative compression strengths and
                            # strains, plus positive ft and Ets (our tension
                            # softening slope magnitude).
                            ops.uniaxialMaterial(
                                "Concrete02", next_mat,
                                -law["compressive_strength"], -law["peak_strain"],
                                -law["residual_strength"], -law["ultimate_strain"],
                                law["unloading_slope_ratio"],
                                law["tensile_strength"], law["tension_softening_modulus"],
                            )
                        else:
                            raise Unsupported(f"material {mat['name']}: {law['kind']} is not translated to OpenSees")
                    else:
                        ops.uniaxialMaterial("Elastic", next_mat, mat["e"])
                    fiber_mat_tags[mat["name"]] = next_mat
                    next_mat += 1
                mat_tag = fiber_mat_tags[mat["name"]]
                sec_tag = next_section
                next_section += 1
                ops.section("Fiber", sec_tag, "-GJ", mat["g"] * s["j"])
                for fb in s["fibers"]:
                    ops.fiber(fb["y"], fb["z"], fb["area"], mat_tag)
                integ_tag = next_integ
                next_integ += 1
                ops.beamIntegration("Legendre", integ_tag, sec_tag, 5)
                fiber_sec_info[fr["section"]] = (sec_tag, integ_tag)
            integ_tag = fiber_sec_info[fr["section"]][1]
            ops.element("dispBeamColumn", next_ele, i, j, k + 1, integ_tag)
        elif is_link(fr):
            ops.uniaxialMaterial("Elastic", next_mat, mat["e"])
            ops.element("Truss", next_ele, i, j, s["area"], next_mat)
            next_mat += 1
        elif s["as2"] > 0:
            ops.element("ElasticTimoshenkoBeam", next_ele, i, j, mat["e"], mat["g"], s["area"], s["j"], s["i22"], s["i33"],
                        s["as2"], s["as3"], k + 1)
        else:
            args = []
            rel_z = (1 if fr["rel_i"][5] else 0) + (2 if fr["rel_j"][5] else 0)
            rel_y = (1 if fr["rel_i"][4] else 0) + (2 if fr["rel_j"][4] else 0)
            if rel_z:
                args += ["-releasez", rel_z]
            if rel_y:
                args += ["-releasey", rel_y]
            ops.element("elasticBeamColumn", next_ele, i, j, s["area"], mat["e"], mat["g"], s["j"], s["i22"], s["i33"], k + 1, *args)
        ele_of[fr["name"]] = next_ele
        next_ele += 1

    for k, s in enumerate(m.get("area_sections", [])):
        if s.get("bending_thickness") is not None:
            raise Unsupported(f"area section {s['name']}: a separate bending thickness")
        s["tag"] = 1000 + k
        ops.section("ElasticMembranePlateSection", s["tag"], s["mat"]["e"], s["mat"]["nu"], s["thickness"], 0.0)
    for a in m.get("areas", []):
        # MITC4 is Struktal's own shell, so agreeing with it says little.
        # STRUKTAL_OPENSEES_SHELL=dkgq asks for the DKG family instead: a
        # different formulation in the same code.
        kind = SHELLS[SHELL_FAMILY][0 if len(a["joints"]) == 4 else 1]
        ops.element(kind, next_ele, *[tags[n] for n in a["joints"]], a["sec"]["tag"])
        next_ele += 1

    for c in m.get("constraints", []):
        names = c["joints"]
        master, slaves = tags[names[0]], [tags[n] for n in names[1:]]
        if c["kind"] == "Diaphragm":
            ops.rigidDiaphragm("XYZ".index(c.get("axis", "Z")) + 1, master, *slaves)
        elif c["kind"] == "Body":
            for s_ in slaves:
                ops.rigidLink("beam", master, s_)
        else:
            dofs = [d + 1 for d in range(6) if c["components"][d]]
            for s_ in slaves:
                ops.equalDOF(master, s_, *dofs)

    if history is not None:
        return solve_history_after_build(m, history, loads, tags, ground_of, ele_of, joint_loads)

    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    for name, vals in joint_loads.items():
        ops.load(tags[name], *vals)
    for name, vals in loads["imposed"].items():
        j = m["by_joint"][name]
        for d, v in enumerate(vals):
            if v != 0.0:
                target = tags[name] if j["restraint"][d] else ground_of[name]
                ops.sp(target, d + 1, v)
    for fr in m["frames"]:
        if is_link(fr):
            continue
        span = loads["frames"][fr["name"]]
        e1, e2, e3 = fr["axes"]
        if any(v != 0.0 for v in span["uniform"]):
            w = span["uniform"]
            ops.eleLoad("-ele", ele_of[fr["name"]], "-type", "-beamUniform", dot(w, e2), dot(w, e3), dot(w, e1))
        for rel, g in span["points"]:
            ops.eleLoad("-ele", ele_of[fr["name"]], "-type", "-beamPoint", dot(g, e2), dot(g, e3), rel, dot(g, e1))
        for start, end, w, _ in span["segments"]:
            ops.eleLoad("-ele", ele_of[fr["name"]], "-type", "-beamUniform", dot(w, e2), dot(w, e3), dot(w, e1), start, end)

    ops.system("UmfPack")
    ops.numberer("RCM")
    ops.constraints("Transformation")
    if m.get("_corotational") or (m.get("_pdelta") and m.get("_material")):
        steps = max(1, int(m.get("_steps", 1)))
        ops.integrator("LoadControl", 1.0 / steps)
        ops.algorithm("Newton")
        ops.test("NormDispIncr", 1e-10, 100)
        nsteps = steps
    elif m.get("_pdelta"):
        ops.integrator("LoadControl", 1.0)
        ops.algorithm("Newton")
        ops.test("NormDispIncr", 1e-10, 100)
        nsteps = 1
    elif m.get("_material"):
        steps = max(1, int(m.get("_steps", 1)))
        control = m.get("_control") or {"type": "Load"}
        if control.get("type") == "Displacement":
            # OpenSees DisplacementControl needs its predictor tangent; with a
            # perfectly plastic plateau the current tangent vanishes, so ask
            # for the initial tangent (DisplacementControl.cpp `-initial`).
            ops.algorithm("ModifiedNewton", "-initial")
        else:
            ops.algorithm("Newton")
        ops.test("NormDispIncr", 1e-10, 100)
        if control.get("type") == "Displacement":
            j = m["by_joint"][control["joint"]]
            dof = ["UX", "UY", "UZ", "RX", "RY", "RZ"].index(control["component"]) + 1
            ops.integrator("DisplacementControl", tags[j["name"]], dof, control["target"] / steps, "-initial")
        elif control.get("type") == "ArcLength":
            # OpenSees ArcLength constrains ||du||^2 + (alpha dlambda)^2 = s^2
            # (ArcLength.cpp: dLambda = sqrt(s^2/(dUhat.dUhat + alpha^2))).
            # Struktal CALM weights the load increment by psi ||f_ref||, so
            # alpha = psi ||f_ref||. The reference norm here is the nodal load
            # vector; span loads would need an equivalent-load assembly.
            spans = [sp for fr in loads["frames"].values() for sp in
                     fr["uniform"] + fr["points"] + fr["segments"] + fr["moments"] + fr["moment_segments"]]
            if any(abs(v) > 0.0 for sp in loads["frames"].values() for v in sp["uniform"]) or any(
                    sp["points"] or sp["segments"] or sp["moments"] or sp["moment_segments"]
                    for sp in loads["frames"].values()):
                raise Unsupported("arc-length reference norm with span loads is not translated to OpenSees")
            del spans
            joint_norm = math.sqrt(sum(v * v for vals in loads["joints"].values() for v in vals))
            alpha = float(control.get("psi", 0.0)) * joint_norm
            ops.integrator("ArcLength", control["step_length"], alpha)
        else:
            ops.integrator("LoadControl", 1.0 / steps)
        nsteps = steps
    else:
        ops.integrator("LoadControl", 1.0)
        ops.algorithm("Linear")
        nsteps = 1
    ops.analysis("Static")
    if ops.analyze(nsteps) != 0:
        raise RuntimeError("analysis failed: singular system or no convergence")
    ops.reactions()

    out = {}
    for j in m["joints"]:
        tag = tags[j["name"]]
        disp = list(ops.nodeDisp(tag))
        reaction = list(ops.nodeReaction(tag))
        imposed = loads["imposed"].get(j["name"], [0.0] * 6)
        for d in range(6):
            if j["springs"][d] > 0.0:
                reaction[d] = j["springs"][d] * (imposed[d] - disp[d])
        out[j["name"]] = {"disp": disp, "reaction": reaction}
    return out


if __name__ == "__main__":
    main("OpenSeesPy", importlib.metadata.version("openseespy"), solve_case, solve_modes, solve_spectrum,
         solve_history=solve_history)
