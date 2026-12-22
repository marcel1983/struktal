# Comparativa no lineal Struktal / OpenSees

Fecha: 2026-12-21. Struktal 0.1.0 con esquema v21 (fases 1, 2 parcial, 3 parcial, 4 parcial y 5 parcial del plan no lineal: P-Delta, P-Delta con fibras, materiales/fibras, hormigón con histéresis y daño Mazars, enlaces, cables y tendones, control por desplazamiento y arco, pandeo lineal, grandes desplazamientos corotacionales e historia temporal con Newmark/HHT, base y multi-apoyo) frente a OpenSeesPy 3.8.0.0 (repositorio OpenSees/OpenSees, rama `master`). OpenSees es segunda opinión externa (decisión 0013), no referencia de los casos. Las referencias de Struktal son las soluciones cerradas de `verification/cases/`.

## Resumen

| Capacidad no lineal | OpenSees | Struktal | Estado |
|---|---|---|---|
| P-Delta en barras y con fibras | `geomTransf PDelta` + `elasticBeamColumn`/`dispBeamColumn` | `NonlinearStatic` con `geometric: PDelta` (barras y fibras, pasos de carga) | **Implementado**; verificado con solución exacta (V-PD-001 y V-CORO-002); `FORM-DIFF` frente a OpenSees por orden de convergencia |
| Detección de pérdida de estabilidad P-Delta | devuelve números por encima de la carga crítica | `partial / physical_limit` con mensaje | Struktal más estricto |
| Materiales uniaxiales (acero, hormigón, daño) | `uniaxialMaterial Steel01`, `ElasticPP`, `Concrete01/02`, `Mazars` no existe, ... | `materials[].nonlinear`: `Bilinear` (endurecimiento o ablandamiento lineal), `ElasticPerfectlyPlastic`, `AsymmetricElastic`, `Concrete` (envolvente e histéresis de descarga/recarga) y `Mazars` (daño escalar) | **Parcial** (fase 2): coinciden `Steel01` en V-NL-001/V-CTRL-002 y `Concrete02` en V-CONC-001; `Mazars` y `AsymmetricElastic` son `n/a` en OpenSees; sin `Steel02`, `Hysteretic` genérico, `ElasticPPGap` ni ciclos estructurales |
| Secciones de fibra / plasticidad distribuida | `section Fiber` + `forceBeamColumn`/`dispBeamColumn` | `sections[].fibers` + barra Euler–Bernoulli con Newton y `steps`; P-Delta y corotacional | **Parcial** (fases 2 y 4): fibras homogéneas y control de carga/desplazamiento/arco, P-Delta con fibras y corotacional; hormigón y daño Mazars en fibras; coincide con OpenSees `dispBeamColumn` en V-NL-002, V-CTRL-001/002 y V-CONC-001 |
| Control por desplazamiento y longitud de arco | `integrator DisplacementControl`, `ArcLength`, `algorithm Newton/ModifiedNewton` | `NonlinearControl` (`Displacement`, `ArcLength` CALM de OOFEM) con LU indefinido/no simétrico | **Implementado** para `geometric: None` en `NonlinearStatic` (decisión 0046); V-CTRL-001/002 coinciden con OpenSees `match`; sin búsqueda de línea ni control en P-Delta/pushover concentrado |
| Enlaces lineales y no lineales, cables y tendones | `zeroLength`/`twoNodeLink` + materiales; `cable`; tendones | `links[]` (`Elastic`, `Gap`, `Hook`, `Bilinear`), `cables[]` tensos con sag/tensión y `tendons[]` equivalentes | **Parcial** (decisión 0050): V-LINK-001/003 y V-TENDON-001/002 coinciden con OpenSees (`match`); V-LINK-002 Gap/Hook y V-CABLE-001 son `n/a`; sin amortiguadores viscosos, fricción dependiente de velocidad, cable flojo/gran geometría, orientación local ni S2K |
| Barras solo tracción / solo compresión | `ElasticPPGap`/`ENT` en cerchas | `frames[].tension_only` / `compression_only` | **Implementado** (decisión 0031, portado de PyNiteFEA); V-TC-001 coincide exactamente con PyNiteFEA 3.3.0 (`match`) |
| Material elástico asimétrico tracción/compresión | sin ley exacta equivalente | `AsymmetricElastic` (portado de OOFEM `isoasymm1d`) | **Implementado** (decisión 0032); V-MAT-001 con fórmula y bisección independiente; OpenSees `n/a` |
| Grandes desplazamientos | `geomTransf Corotational` | `NonlinearStatic` con `geometric: Corotational` (tríada media nodal, tangente consistente por números duales, pasos con recorte adaptativo) | **Implementado** (decisión 0048) para barras elásticas y con fibra con cargas nodales; V-CORO-001 (OpenSees `match`), V-CORO-003 (OpenSees no converge al entrar en fluencia); sin áreas, láminas, liberaciones, offsets, T/C, cargas de vano ni control no lineal |
| Pandeo lineal | `linearstability.C` de OOFEM como base | `LoadCase::Buckling` (`K φ = λ G φ`) | **Implementado** (decisión 0047) para barras elásticas; V-BUCK-001/002 contra soluciones cerradas/estabilidad continua; oráculos del arnés `n/a`; sin post-pandeo/imperfecciones |
| Historia temporal lineal y no lineal | `integrator Newmark`/`HHT`/`GeneralizedAlpha`, `Transient`, `uniformExcitation`, `multiSupportPattern` | `LoadCase::TimeHistory` modal y directo (Newmark/HHT, Rayleigh/modal uniforme, base y multi-apoyo, Newton no lineal), `time_functions[]` lineales a trozos y resultados v9 con `CaseResult.history` | **Parcial verificada** (decisión 0051): V-TH-001..006; OpenSees `match` en 9 casos de carga y `n/a` en multi-apoyo; faltan `Generalized-alpha`, condiciones iniciales, historia con P-Delta/corotacional, amortiguadores viscosos y persistencia por bloques |
| Láminas/sólidos no lineales, capas | `ShellMITC4`/`ASDShell`/`LayeredShell`, sólidos | láminas lineales | No implementado (fase 6) |
| Construcción por etapas, fluencia, retracción, pretensado | activar/desactivar, materiales dependientes del tiempo | no existe | No implementado (fase 7) |
| Estado estacionario, PSD, FNA, fuerza objetivo, cargas móviles | comandos de frecuencia y carga móvil | no existe | No implementado (fase 8) |

**Conclusión de alcance:** Struktal cubre la fase 1 (P-Delta en barras), parte de la fase 3 (enlaces lineales y no lineales, cables y tendones), parte de la fase 4 (pandeo lineal, grandes desplazamientos corotacionales y P-Delta con fibras), parte de la fase 5 (historia temporal modal y directa lineal/no lineal con Newmark/HHT, base y multi-apoyo, decisión 0051) y la fase 2 está parcial (materiales bilineal —con ablandamiento lineal opcional—, elastoplástico perfecto, ley asimétrica, hormigón con histéresis `Concrete` y daño `Mazars`, secciones de fibra homogéneas, Newton con control de carga, desplazamiento y longitud de arco CALM). **No iguala el alcance no lineal de OpenSees**: faltan `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, secciones mixtas, amortiguadores viscosos, fricción dependiente de velocidad, búsqueda de línea/variantes de Newton, control en P-Delta/pushover concentrado, P-Delta en láminas, post-pandeo/imperfecciones, `Generalized-alpha`, condiciones iniciales, historia con geometría no lineal y láminas/sólidos no lineales; las fases 2 (resto), 5 (resto) y 6 a 8 están en `docs/plan-no-lineal.md`.

## Ejemplo 1 — P-Delta en voladizo (implementado en ambos)

Modelo: columna vertical de 5 m, empotrada en la base, `E = 200 GPa`, `A = 0.01 m²`, `I33 = I22 = 1e-4 m⁴`, sin área de cortante (Euler–Bernoulli), carga lateral `H = 1000 N` en +X y compresión axial `P = 500 kN` en la punta. Malla de 32 tramos. `P/P_cr = 0.253`.

**Struktal** (`verification/cases/V-PD-001/model.json`, extracto):

```json
{
  "schema_version": 9,
  "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 32}}],
  "joint_loads": [{"pattern": "L", "joint": "T", "values": [1000.0, 0.0, -500000.0, 0.0, 0.0, 0.0]}],
  "load_cases": [
    {"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "L", "scale": 1.0}]},
    {"type": "NonlinearStatic", "name": "PD", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "PDelta"}
  ]
}
```

```bash
target/release/struktal solve verification/cases/V-PD-001/model.json
```

**OpenSeesPy 3.8** (equivalente; también en `tools/oracles/opensees_runner.py`):

```python
import openseespy.opensees as ops
E, A, I, L, H, P = 200e9, 0.01, 1e-4, 5.0, 1000.0, 5e5
ops.wipe(); ops.model("basic", "-ndm", 3, "-ndf", 6)
for i in range(33):
    ops.node(i + 1, 0.0, 0.0, L * i / 32)
ops.fix(1, 1, 1, 1, 1, 1, 1)
ops.geomTransf("PDelta", 1, 0.0, 1.0, 0.0)      # vecxz = +Y
for e in range(32):
    ops.element("elasticBeamColumn", e + 1, e + 1, e + 2, A, E, E / 2.6, 2e-4, I, I, 1)
ops.timeSeries("Constant", 1); ops.pattern("Plain", 1, 1)
ops.load(33, H, 0.0, -P, 0.0, 0.0, 0.0)
ops.system("UmfPack"); ops.numberer("RCM"); ops.constraints("Transformation")
ops.integrator("LoadControl", 1.0); ops.algorithm("Newton")
ops.test("NormDispIncr", 1e-10, 100); ops.analysis("Static")
ops.analyze(1); ops.reactions()
```

Solución exacta de viga-columna: `w(L) = H (tan(kL) − kL)/(P k)`, `θ(L) = H (sec(kL) − 1)/P`, `M(0) = −H tan(kL)/k`, con `k² = P/(EI)`.

| Magnitud | Exacta | Struktal (32 tramos) | Error Struktal | OpenSees `PDelta` (32 tramos) | Error OpenSees |
|---|---:|---:|---:|---:|---:|
| UX punta [m] | 2.7806153251e-3 | 2.7806153236e-3 | 5.4e-10 | 2.7804264564e-3 | 6.8e-5 |
| RY punta [rad] | 8.4316781113e-4 | 8.4316781066e-4 | 5.5e-10 | 8.4311006004e-4 | 6.8e-5 |
| MY base [N·m] | −6390.3076626 | −6390.3076625 | 4.7e-12 | −6390.2132282 | 1.5e-5 |
| UX caso lineal [m] | 2.0833333333e-3 | 2.0833333333e-3 | ~0 | 2.0833333333e-3 | ~0 |
| MY caso lineal [N·m] | −5000 | −5000 | ~0 | −5000 | ~0 |

- `tools/compare_engines.py`: `V-PD-001 LIN` → `match`; `V-PD-001 PD` → `FORM-DIFF` (la transformación P-Delta de OpenSees converge como O(h²); la rigidez geométrica consistente de Hermite de Struktal como O(h⁴)).
- Caso con carga 1,5 veces la de Euler (`V-PD-002`): Struktal termina en `partial / physical_limit` («stiffness is no longer positive definite»); OpenSees con `PDelta` + `Newton` devuelve números sin avisar. `tools/compare_engines.py` lo marca `ONLY-ST`.

## Ejemplo 2 — Material elastoplástico bilineal (implementado parcialmente en ambos)

Barra axial de 2 m, `A = 1e-3 m²`, `E = 200 GPa`, `fy = 250 MPa` y endurecimiento cinemático `b = 0.01`, carga axial de 400 kN.

**Struktal** (`verification/cases/V-NL-001/model.json`, sección con fibras y material `Bilinear`):

```json
{
  "schema_version": 10,
  "materials": [{"name": "S", "e": 200000000000.0, "nu": 0.3,
                 "nonlinear": {"kind": "Bilinear", "yield_stress": 250000000.0, "hardening": 0.01}}],
  "sections": [{"name": "B", "material": "S", "j": 1e-6,
                "fibers": [{"area": 0.00025, "y": -0.02, "z": -0.02}, "… 4 fibras simétricas"]}],
  "load_cases": [
    {"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "L", "scale": 1.0}]},
    {"type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "L", "scale": 1.0}],
     "geometric": "None", "steps": 8, "max_iterations": 50, "tolerance": 1e-11}
  ]
}
```

```bash
target/release/struktal solve verification/cases/V-NL-001/model.json
```

**OpenSeesPy 3.8** (equivalente):

```python
import openseespy.opensees as ops
E, A, L, fy, b = 200e9, 1e-3, 2.0, 250e6, 0.01
ops.wipe(); ops.model("basic", "-ndm", 1, "-ndf", 1)
ops.node(1, 0.0); ops.node(2, L); ops.fix(1, 1)
ops.uniaxialMaterial("Steel01", 1, fy, E, b)
ops.element("Truss", 1, 1, 2, A, 1)
ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(2, 50_000.0)
ops.system("UmfPack"); ops.numberer("RCM"); ops.constraints("Transformation")
ops.integrator("LoadControl", 1.0); ops.algorithm("Newton")
ops.test("NormDispIncr", 1e-12, 50); ops.analysis("Static")
for _ in range(8):
    ops.analyze(1)
```

| Programa | Resultado a 400 kN |
|---|---|
| Fórmula cerrada | `u = ey L + (P - Fy)/(b E A/L) = 0.1525 m` (cede en 250 kN y 2,5 mm) |
| Struktal `NonlinearStatic` (`Bilinear`) | `u = 0.1525 m`; residual relativo 8,7e-16; 8 pasos, 10 iteraciones de Newton; `compare_engines.py`: `match`, peor error 4,2e-9 de la tolerancia |
| OpenSees `Steel01` + `Truss` | `u = 0.1525 m` |
| Struktal `LinearStatic` / OpenSees elástico | `u = 0.004 m` |

## Ejemplo 3 — Sección de fibra y plasticidad distribuida (implementado parcialmente en ambos)

Columna en voladizo de 2 m, sección 0,3 × 0,2 m con 20 × 4 fibras `Bilinear` (`fy = 250 MPa`, `E = 200 GPa`, `b = 0.01`), momento constante en la punta que da una curvatura de referencia `κ = 0.02 1/m`.

**Struktal** (`verification/cases/V-NL-002/model.json`): barras Euler–Bernoulli con 5 puntos de Gauss–Legendre y Newton en 10 pasos de carga; tensor de sección integrado sobre las 80 fibras con estado plástico confirmado por fibra.

**OpenSeesPy 3.8** (equivalente; también en `tools/oracles/opensees_runner.py`):

```python
import openseespy.opensees as ops
E, fy, b, L, d, w = 200e9, 250e6, 0.01, 2.0, 0.3, 0.2
ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3)
ops.node(1, 0.0, 0.0); ops.node(2, L, 0.0); ops.fix(1, 1, 1, 1)
ops.uniaxialMaterial("Steel01", 1, fy, E, b)
ops.section("Fiber", 1, "-GJ", E / 2.6 * 1e-4)
for iy in range(20):
    for iz in range(4):
        ops.fiber(-d/2 + (iy + 0.5) * d/20, -w/2 + (iz + 0.5) * w/4, d/20 * w/4, 1)
ops.beamIntegration("Legendre", 1, 1, 5)
ops.geomTransf("Linear", 1); ops.element("dispBeamColumn", 1, 1, 2, 1, 1)
# momento en punta M = 1 065 771 N*m, LoadControl en 10 pasos, Newton
```

| Programa | UZ punta [m] | RY punta [rad] | MY reacción [N·m] |
|---|---:|---:|---:|
| Referencia (suma de fibras en `tools/gen_cases.py`) | 0,0400 | −0,0400 | 1 065 771 |
| Struktal `NonlinearStatic` (10 pasos) | 0,0400 | −0,0400 | 1 065 771,0 |
| OpenSees `dispBeamColumn` + `section Fiber` | coincide (`match`, peor error 1,1e-6 de la tolerancia) | | |
| Struktal `LinearStatic` | 0,023743 | −0,023743 | 1 065 771 |
| OpenSees elástico (misma sección) | coincide (`match`) | | |

- `tools/compare_engines.py`: V-NL-001 `LIN/NL` y V-NL-002 `LIN/NL` → `match` (4/4).
- Límites de Struktal en esta fase: sin `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, hormigón armado con secciones mixtas ni ciclos estructurales (el hormigón con histéresis y el daño Mazars se añadieron en la decisión 0049, sección 3e; los enlaces Gap/Hook/Bilinear, cables tensos y tendones en la decisión 0050, sección 3f); control por desplazamiento/arco disponible solo con `geometric: None` en `NonlinearStatic` (decisión 0046), no en P-Delta ni en el `Pushover` concentrado; P-Delta con fibras y corotacional desde la decisión 0048; sin P-Delta en láminas; sin liberaciones ni asientos impuestos en barras con fibras no lineales; secciones de un solo material; sin importación S2K de materiales no lineales.

## Ejemplo 3b — Control por desplazamiento y longitud de arco (implementado en ambos)

Barra axial de un solo GDL libre en `UX` (nudo 2), `A = 1e-3 m²`, `L = 2 m`, `E = 200 GPa`, `fy = 250 MPa`, cuatro fibras simétricas y carga de referencia `P_ref = 500 kN`. El modelo usa `NonlinearStatic` con `geometric: "None"` y `control` (esquema v16).

- **`V-CTRL-001` (control por desplazamiento)**: material `ElasticPerfectlyPlastic`; `steps = 8`, `target = 0.02 m`. En la meseta `F_int = Fy = 250 kN`, `λ = Fy/P_ref = 0.5`, reacción `FX = −250 kN`, estación `P = 250 kN` y trabajo externo `0.5 Fy uy + Fy (u − uy) = 4687.5 J`. Struktal lo resuelve con el sistema aumentado no simétrico `[K, -f; e_cᵀ, 0]` con `faer` y `skyline`; OpenSees `Steel01` + `DisplacementControl ... -initial` coincide (`match`, 23 valores, peor 1,2e-10 de la tolerancia).
- **`V-CTRL-002` (longitud de arco CALM)**: material `Bilinear` con ablandamiento lineal `b = -0.05`; un paso con `psi = 1e-8` y `ΔL = 0.02 m`. La recta post-pico `λ(u) = (Fy + k_post (u − uy))/P_ref` y la esfera `u² + (psi P_ref λ)² = ΔL²` dan una raíz física `u = 0.019933604 m`, `λ = 0.325663958`, `F_int = 162.832 kN`. Struktal coincide con la fórmula cerrada y con OpenSees `ArcLength` (`alpha = psi ||f_ref|| = 0.005`, 23 valores, peor 1,7e-7 de la tolerancia).
- El predictor CALM y las correcciones de Newton usan LU para tangentes que pueden ser negativas o singulares; la adaptación de longitud y los reinicios siguen OOFEM `calmls.C`. En `tools/oracles/opensees_runner.py` las cargas se escalaron con una serie temporal lineal (`timeSeries Linear`) y `DisplacementControl` recibe `-initial` para la meseta perfectamente plástica.

## Ejemplo 3c — Pandeo lineal (implementado en Struktal; sin traducción fiel en los oráculos)

- **`V-BUCK-001`**: columna fija en la base y libre en punta (`L = 5 m`, `A = 0.01 m²`, `I33 = 1e-4 m⁴`, `I22 = 4e-4 m⁴`, `E = 200 GPa`, `P_ref = 1 MN`, 64 tramos). Factores críticos de Euler en los planos débil y fuerte: `1.9739208802` y `7.8956835209`; Struktal da errores relativos ~7,3e-10 y ~4,8e-10. Comprueba además la solución lineal de referencia (acortamiento, reacción y axil).
- **`V-BUCK-002`**: pórtico de dos columnas empotradas (`H = 4 m`) con viga (`B = 6 m`), carga vertical igual en ambos nudos superiores (`P_ref = 1 MN`) y grados fuera del plano restringidos. La referencia independiente es la primera pérdida de definición positiva del determinante continuo de viga-columna con funciones de estabilidad (`φ = L√(P/EI)`) en el plano X-Z, resuelto por bisección en `tools/gen_cases.py`: `λ = 8.247882873`; Struktal (64 tramos) da error relativo ~2,5e-9.
- `tools/oracles/opensees_runner.py`/`common.py` marcan `Buckling` como `n/a`: el script de OpenSees usado no traduce un problema de autovalores de pandeo (no hay una traducción directa y fiel con los elementos actuales). La validación es contra las referencias analíticas/continuas; `oracle_pending` frente a SAP2000.

## Ejemplo 3d — Grandes desplazamientos corotacionales y P-Delta con fibras (implementado en Struktal)

- **`V-CORO-001`**: voladizo elástico de 5 m con momento puro en punta que produce `θ = M L/(E I) = 1 rad` (16 tramos). Contra el arco circular continuo: `UX = L sin θ/θ − L`, `UZ = L(1−cos θ)/θ`, `RY = −θ`, `MY = M`; Struktal da errores de malla ~0,09 % en UX y ~0,02 % en UZ (`mesh-convergence-v1`), residual ~1,8e-12 y equilibrio ~2e-14; OpenSees `Corotational` + `elasticBeamColumn` coincide (`match`, 18 valores).
- **`V-CORO-002`**: columna con `P = 20 kN`, `H = 100 N`, sección de cuatro fibras (`A = 0.01 m²`, `I33 = I22 = 4e-6 m⁴`, `Bilinear` con `fy = 1 GPa`), 32 tramos y `geometric: PDelta` en 4 pasos. Contra las funciones exactas de estabilidad de viga-columna: errores relativos ~7e-10 en UX, RY y MY base; pasa con ambos backends; OpenSees P-Delta con `dispBeamColumn` y fibras da `FORM-DIFF` por la convergencia O(h²)/O(h⁴) de la transformación P-Delta.
- **`V-CORO-003`**: voladizo plano de 8 tramos con 80 fibras `Bilinear` (`fy = 250 MPa`, `E = 200 GPa`, `b = 0.01`) y momento puro `M = 1 293 300 N·m` de la suma independiente de fibras para `κ = 0.2 1/m`; comprueba `RY = −1 rad`, el desplazamiento del arco continuo con error ~0,35 % en UX (`mesh-convergence-v1`), `MY = M` y equilibrio; pasa con ambos backends. OpenSees `Corotational` + `dispBeamColumn`/`forceBeamColumn` no converge al entrar en fluencia (fallo del motor, no diferencia de resultados), por lo que no se usa como oráculo de este caso; `oracle_pending` SAP2000.

## Ejemplo 3e — Hormigón con histéresis y daño de Mazars (implementado en Struktal)

- **`V-CONC-001`**: barra de fibra de longitud `L = 2 m` y área `A = 0.01 m²` con `Concrete` (`E0 = 2 f_c/eps_c0 = 30 GPa`, `f_c = 30 MPa`, `eps_c0 = 0.002`, `f_cu = 5 MPa`, `eps_cu = 0.01`, `lambda = 0.1`, `f_t = 3 MPa`, `E_ts = 30 GPa`) y control por desplazamiento (esquema v19, resultados v7). Bajo compresión a `eps = -0.006`, la rama de ablandamiento da `sigma = -17.5 MPa` y `N = -175 kN`; bajo tracción a `eps = 0.00015`, la rama de ablandamiento da `sigma = 1.5 MPa` y `N = 15 kN`. Struktal coincide con ambas fórmulas cerradas y OpenSees `Concrete02` da `match` en los dos casos (23 valores cada uno, peor 3,3e-10 y 4,8e-10 de la tolerancia).
- **`V-MAZ-001`**: la misma barra con `Mazars` (`e0 = 1e-4`, `At = Ac = 0.8`, `Bt = 2000`, `Bc = 1000`, `nu = 0.2`, `E = 30 GPa`). En tracción `eps = 4e-4` da `kappa = eps = 4e-4`, `damage = 0.5109506911` y `sigma = 5.8685917 MPa`; en compresión `eps = -0.001` la contracción lateral da `kappa = sqrt(2) nu |eps| = 2.828427e-4`, `damage = 0.2629700018` y `sigma = -22.1109 MPa`. Struktal pasa con ambos backends contra la fórmula independiente; OpenSees no traduce `Mazars` (`n/a`).
- En la ley `Concrete`, la descarga desde el máximo compresivo usa una pendiente que degrada de `E0` a `lambda E0` con la deformación máxima, deja una deformación residual sin tensión hasta cero y recarga por la misma recta; la tracción descarga por la secante al origen. Estas ramas cíclicas se verifican en las pruebas unitarias de `fibers.rs` (commit/revert y equivalencia con el resorte), no en un caso estructural, porque `NonlinearStatic` solo aplica una escala monótona del patrón.
- En `Mazars`, el daño es monótono (`omega = max`), la tensión es `(1 - omega) E eps` y la tangente es consistente mientras el daño crece y secante `(1 - omega) E` al descargar. No se reproduce la desactivación de daño en compresión uniaxial de la rama 1D de OOFEM.
- Límites: secciones de fibra homogéneas; sin `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, secciones mixtas, carga cíclica estructural ni S2K no lineal; `oracle_pending` frente a SAP2000.

## Ejemplo 3f — Enlaces, cables y tendones (implementado parcialmente en ambos)

- **`V-LINK-001`**: dos nudos con un enlace `Elastic` en `UX` y `RX` (`k = 2e5 N/m`, `kr = 1e5 N·m/rad`), cargas `1000 N` y `400 N·m`. Struktal da `u = 0.005 m`, `θ = 0.004 rad`, reacciones `−1000 N` y `−400 N·m` y trabajo `3.3 J`; pasa con ambos backends. OpenSees `zeroLength` con `Elastic` coincide (`match`, 22 valores, peor 2,2e-10 de la tolerancia).
- **`V-LINK-002`**: `Gap` y `Hook` en paralelo con una barra axial (`kf = 1e6`, `kg = 2e6`, `kh = 3e6`, `gg = 0.001`, `gh = 0.002`); tracción `5000 N`: gap abierto y hook activo con `u = 2,75e-3 m`; compresión `−8000 N`: hook holgado y gap activo con `u = −3,333e-3 m`. Pasa con ambos backends contra las fórmulas; OpenSees no traduce con fidelidad las leyes de contacto (`n/a`).
- **`V-LINK-003`**: enlace `Bilinear` (`k = 2e6`, `Fy = 4000 N`, `b = 0.1`) en paralelo con una barra `kf = 1e6` a `10 kN`; `u = 5,333e-3 m`, enlace `4666,67 N`, barra `5333,33 N`. Pasa con ambos backends y coincide con OpenSees `zeroLength` + `Steel01` (`match`, 23 valores).
- **`V-CABLE-001`**: cable horizontal `L = 10 m`, `sag = 0.25 m`, `w = 1 N/m`, `H = 50 N`; el peso propio `10 N` se reparte en los dos anclajes y las reacciones son `±50 N` horizontales y `+5 N` verticales, con tracción `50 N`. Pasa con ambos backends; OpenSees no traduce la rigidez transversal de un cable tenso (`n/a`).
- **`V-TENDON-001` / `V-TENDON-002`**: tendón recto `T = 2500 N` y tendón quebrado `T = 1000 N` con desviador en el joint interior; las reacciones son las opuestas a las cargas equivalentes de anclaje y desviador. Pasan con ambos backends y coinciden con OpenSees (`match`, 24 y 36 valores).
- Límites: enlaces en ejes globales sin orientación local; leyes no lineales en `NonlinearStatic` con `geometric: None` o `TimeHistory` directo (decisión 0051); sin amortiguadores viscosos ni fricción dependiente de velocidad; cable tenso linealizado sin holgura/gran geometría; tendón solo como cargas equivalentes, sin rigidez ni pérdidas; `oracle_pending` frente a SAP2000.

## Ejemplo 4 — Grandes desplazamientos corotacionales (implementado en ambos)

Voladizo horizontal de 5 m, `E = 200 GPa`, `I = 1e-4 m⁴`, `A = 0.01 m²`, carga vertical en punta `P = 600 kN`; el mismo modelo puede compararse con OpenSees:

```python
import openseespy.opensees as ops
ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3)
ops.node(1, 0.0, 0.0); ops.node(2, 5.0, 0.0); ops.fix(1, 1, 1, 1)
ops.geomTransf("Corotational", 1)
ops.element("elasticBeamColumn", 1, 1, 2, 0.01, 200e9, 1e-4, 1)
ops.timeSeries("Constant", 1); ops.pattern("Plain", 1, 1); ops.load(2, 0.0, -600000.0, 0.0)
ops.system("UmfPack"); ops.numberer("RCM"); ops.constraints("Transformation")
ops.integrator("LoadControl", 1.0); ops.algorithm("Newton")
ops.test("NormDispIncr", 1e-10, 100); ops.analysis("Static"); ops.analyze(1)
print(ops.nodeDisp(2))
```

| Programa | UX [m] | UY [m] | RZ [rad] |
|---|---:|---:|---:|
| OpenSees `Linear` / `PDelta` | 0 | −1,2500 | −0,3750 |
| OpenSees `Corotational` | −0,1462 | −1,2017 | −0,3640 |
| Struktal `LinearStatic` / `PDelta` (sin axil P-Delta no actúa) | 0 | −1,2500 | −0,3750 |
| Struktal `NonlinearStatic` `geometric: Corotational` | implementado (decisión 0048); `V-CORO-001/003` verificados contra arco circular y suma de fibras | | |

Struktal ya tiene transformación corotacional y grandes desplazamientos (F12-004, decisión 0048); el ejemplo de la tabla sirve para contrastar con OpenSees, mientras que las referencias independientes de Struktal son `V-CORO-001` (arco circular elástico) y `V-CORO-003` (sección de fibra elastoplástica).

## Ejemplo 5 — Historia temporal lineal y no lineal (implementado parcialmente en ambos)

- **`V-TH-001` (modal lineal 1 GDL):** resorte a tierra y masa añadida (`m = 1000 kg`, `k = m(2π)²`, `F = 1000 N`, `dt = 0.01 s`, 50 pasos). Modal de un modo sin amortiguamiento contra `u = F/k(1 - cos ωt)`, `v = F/k ω sin ωt`, `a = F/m cos ωt`; Struktal da errores de discretización dentro de `time-history-v1` (`rtol = 5e-3`) con `faer` y `skyline`; OpenSees `Newmark`/`Transient` coincide (`match`, 12 valores).
- **`V-TH-002` (directa lineal, Newmark/HHT):** el mismo oscilador con Newmark sin amortiguar, Newmark con Rayleigh de rigidez (`ζ = 0.05`, `a1 = 2ζ/ω`) y HHT `α = -0.02` amortiguado; los tres contra la forma cerrada en dos instantes; ambos backends pasan y OpenSees coincide en los tres (`match`, 12 valores cada uno). En OpenSees la amortiguación de rigidez en `zeroLength` necesita `-doRayleigh` y la aceleración inicial se fija con `setNodeAccel ... -commit`.
- **`V-TH-003` (2 GDL):** dos masas con resortes a tierra y un enlace elástico acoplándolas (frecuencias 2 y 4 Hz), casos modal de dos modos y directo contra la superposición modal cerrada; ambos backends pasan y OpenSees coincide (`match`, 24 valores por caso).
- **`V-TH-004` (aceleración de base):** `a_g = 3 m/s²` constante en `+X`, casos directo y modal del oscilador de 1 GDL contra `u = -a_g/ω²(1 - cos ωt)`, `v = -a_g/ω sin ωt`, `a = -a_g cos ωt` relativos; ambos backends pasan y OpenSees `UniformExcitation` coincide (`match`, 12 valores por caso).
- **`V-TH-005` (multi-apoyo):** dos apoyos con desplazamientos prescritos opuestos `±0.01 m` y un nudo libre con masa unido por dos enlaces elásticos (`k1 = 2e5`, `k2 = 1e5 N/m`); la excitación efectiva es `k1 p_A + k2 p_C` y la referencia es el oscilador forzado cerrado. Pasa con ambos backends; el arnés de OpenSees no traduce el patrón multi-apoyo (`n/a`).
- **`V-TH-006` (no lineal):** barra de fibra con `Bilinear` perfectamente plástico (`fy = 250 MPa`, `A = 0.001 m²`, `L = 2 m`) y masa de punta de `1000 kg` bajo carga escalón `1.5 Fy`; referencia elástica hasta fluencia y aceleración constante `(F - Fy)/m` después (3 muestras, reacción final `-Fy`). Pasa con ambos backends; OpenSees `Steel01` + `dispBeamColumn` coincide (`match`, 23 valores). El caso multi-apoyo queda `n/a` y el resto de V-TH-001..006 coincide.
- Unitarias propias: validación del esquema v21 (funciones temporales, migración/rechazos, unidades SI, restricciones de método, apoyos, enlaces no lineales) y análisis en ambos backends con oscilador 1 GDL, 2 GDL acoplado, rampa lineal, amortiguamiento modal uniforme, base/multi-apoyo, fibra y enlace bilineal no lineales, y error sin masa (decisión 0051).
- Límites: sin `Generalized-alpha`, condiciones iniciales, historia con P-Delta/corotacional, apoyos prescritos en modal o con no linealidad, amortiguadores viscosos, fricción dependiente de velocidad, persistencia por bloques (T-051), S2K ni contraste SAP2000. `capabilities` declara la historia temporal soportada y deja en `not_supported` `time_history_geometric_nonlinearity`, `generalized_alpha` e `initial_conditions`.

## Cómo reproducir la parte implementada

```bash
cargo build --release
./target/release/struktal verify --backend faer verification/cases/*/case.json
./target/release/struktal verify --backend skyline verification/cases/*/case.json
python3 tools/compare_engines.py --struktal target/release/struktal --engine opensees=/ruta/al/python/con/openseespy V-PD-001 V-PD-002 V-NL-001 V-NL-002 V-CTRL-001 V-CTRL-002 V-BUCK-001 V-BUCK-002 V-CORO-001 V-CORO-002 V-CORO-003 V-CONC-001 V-MAZ-001 V-LINK-001 V-LINK-002 V-LINK-003 V-CABLE-001 V-TENDON-001 V-TENDON-002 V-TH-001 V-TH-002 V-TH-003 V-TH-004 V-TH-005 V-TH-006
```

Salida esperada de `compare_engines.py`: `V-PD-001 LIN` `match`, `V-PD-001 PD` `FORM-DIFF`, `V-PD-002 LIN` `match`, `V-PD-002 PD` `ONLY-ST` (Struktal `physical_limit`, OpenSees devuelve números), `V-NL-001` y `V-NL-002` (lineal y no lineal) `match`, `V-CTRL-001` y `V-CTRL-002` `match`, `V-BUCK-001`/`V-BUCK-002` `n/a` (pandeo lineal no traducido), `V-CORO-001` `match`, `V-CORO-002` `FORM-DIFF`, `V-CORO-003` `ENG-FAIL` (OpenSees no converge al entrar en fluencia), `V-CONC-001` `match` en COMP y TENS (23 valores cada uno), `V-MAZ-001` `n/a` (Mazars no traducido), `V-LINK-001` y `V-LINK-003` `match` con `zeroLength` (`Elastic` y `Steel01`), `V-LINK-002` `n/a` (Gap/Hook), `V-CABLE-001` `n/a` (cable) y `V-TENDON-001/002` `match` (24 y 36 valores); en la tarea 11, `V-TH-001..004` y `V-TH-006` dan `match` con `Transient`/`Newmark`/`HHT`/`uniformExcitation`/`Steel01` y `V-TH-005` (multi-apoyo) es `n/a`.
