# Comparativa no lineal Struktal / OpenSees

Fecha: 2026-12-20. Struktal 0.1.0 con esquema v17 (fases 1 y 2 parciales del plan no lineal: P-Delta, materiales/fibras, control por desplazamiento y arco, pandeo lineal) frente a OpenSeesPy 3.8.0.0 (repositorio OpenSees/OpenSees, rama `master`). OpenSees es segunda opinión externa (decisión 0013), no referencia de los casos. Las referencias de Struktal son las soluciones cerradas de `verification/cases/`.

## Resumen

| Capacidad no lineal | OpenSees | Struktal | Estado |
|---|---|---|---|
| P-Delta en barras | `geomTransf PDelta` + `elasticBeamColumn` | `NonlinearStatic` con `geometric: PDelta` | **Implementado**; verificado con solución exacta; `FORM-DIFF` frente a OpenSees por orden de convergencia |
| Detección de pérdida de estabilidad P-Delta | devuelve números por encima de la carga crítica | `partial / physical_limit` con mensaje | Struktal más estricto |
| Materiales uniaxiales elastoplásticos | `uniaxialMaterial Steel01`, `ElasticPP`, `Concrete01`, ... | `materials[].nonlinear`: `Bilinear` (endurecimiento o ablandamiento lineal), `ElasticPerfectlyPlastic` | **Parcial** (fase 2): sin hormigón ni histéresis; coincide con OpenSees `Steel01` en V-NL-001 y V-CTRL-002 |
| Secciones de fibra / plasticidad distribuida | `section Fiber` + `forceBeamColumn`/`dispBeamColumn` | `sections[].fibers` + barra Euler–Bernoulli con Newton y `steps` | **Parcial** (fase 2): fibras homogéneas y control de carga/desplazamiento/arco; coincide con OpenSees `dispBeamColumn` en V-NL-002 y V-CTRL-001/002 |
| Control por desplazamiento y longitud de arco | `integrator DisplacementControl`, `ArcLength`, `algorithm Newton/ModifiedNewton` | `NonlinearControl` (`Displacement`, `ArcLength` CALM de OOFEM) con LU indefinido/no simétrico | **Implementado** para `geometric: None` en `NonlinearStatic` (decisión 0046); V-CTRL-001/002 coinciden con OpenSees `match`; sin búsqueda de línea ni control en P-Delta/pushover concentrado |
| Enlaces no lineales (gap, hook, fricción, aisladores, amortiguadores) | `zeroLength`/`twoNodeLink` + materiales | no existe | No implementado (fase 3) |
| Barras solo tracción / solo compresión | `ElasticPPGap`/`ENT` en cerchas | `frames[].tension_only` / `compression_only` | **Implementado** (decisión 0031, portado de PyNiteFEA); V-TC-001 coincide exactamente con PyNiteFEA 3.3.0 (`match`) |
| Material elástico asimétrico tracción/compresión | sin ley exacta equivalente | `AsymmetricElastic` (portado de OOFEM `isoasymm1d`) | **Implementado** (decisión 0032); V-MAT-001 con fórmula y bisección independiente; OpenSees `n/a` |
| Grandes desplazamientos | `geomTransf Corotational` | solo P-Delta | No implementado (fase 4) |
| Pandeo lineal | `linearstability.C` de OOFEM como base | `LoadCase::Buckling` (`K φ = λ G φ`) | **Implementado** (decisión 0047) para barras elásticas; V-BUCK-001/002 contra soluciones cerradas/estabilidad continua; oráculos del arnés `n/a`; sin post-pandeo/imperfecciones |
| Historia temporal lineal y no lineal | `integrator Newmark`/`HHT`/`GeneralizedAlpha`, `Transient` | no existe | No implementado (fase 5) |
| Láminas/sólidos no lineales, capas | `ShellMITC4`/`ASDShell`/`LayeredShell`, sólidos | láminas lineales | No implementado (fase 6) |
| Construcción por etapas, fluencia, retracción, pretensado | activar/desactivar, materiales dependientes del tiempo | no existe | No implementado (fase 7) |
| Estado estacionario, PSD, FNA, fuerza objetivo, cargas móviles | comandos de frecuencia y carga móvil | no existe | No implementado (fase 8) |

**Conclusión de alcance:** Struktal cubre la fase 1 (P-Delta y pandeo lineal en barras) y la fase 2 está parcial (materiales bilineal —con ablandamiento lineal opcional—/elastoplástico perfecto/ley asimétrica, secciones de fibra homogéneas, Newton con control de carga, desplazamiento y longitud de arco CALM). **No iguala el alcance no lineal de OpenSees**: faltan hormigón e histéresis, búsqueda de línea/variantes de Newton, control en P-Delta/pushover concentrado, grandes desplazamientos, post-pandeo/imperfecciones, enlaces no lineales, historia temporal y láminas/sólidos no lineales; las fases 2 (resto) a 8 están en `docs/plan-no-lineal.md`.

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
- Límites de Struktal en esta fase: sin hormigón ni histéresis; control por desplazamiento/arco disponible solo con `geometric: None` en `NonlinearStatic` (decisión 0046), no en P-Delta ni en el `Pushover` concentrado; sin P-Delta combinado con fibras; sin liberaciones ni asientos impuestos en barras con fibras no lineales; secciones de un solo material; sin importación S2K de materiales no lineales.

## Ejemplo 3b — Control por desplazamiento y longitud de arco (implementado en ambos)

Barra axial de un solo GDL libre en `UX` (nudo 2), `A = 1e-3 m²`, `L = 2 m`, `E = 200 GPa`, `fy = 250 MPa`, cuatro fibras simétricas y carga de referencia `P_ref = 500 kN`. El modelo usa `NonlinearStatic` con `geometric: "None"` y `control` (esquema v16).

- **`V-CTRL-001` (control por desplazamiento)**: material `ElasticPerfectlyPlastic`; `steps = 8`, `target = 0.02 m`. En la meseta `F_int = Fy = 250 kN`, `λ = Fy/P_ref = 0.5`, reacción `FX = −250 kN`, estación `P = 250 kN` y trabajo externo `0.5 Fy uy + Fy (u − uy) = 4687.5 J`. Struktal lo resuelve con el sistema aumentado no simétrico `[K, -f; e_cᵀ, 0]` con `faer` y `skyline`; OpenSees `Steel01` + `DisplacementControl ... -initial` coincide (`match`, 23 valores, peor 1,2e-10 de la tolerancia).
- **`V-CTRL-002` (longitud de arco CALM)**: material `Bilinear` con ablandamiento lineal `b = -0.05`; un paso con `psi = 1e-8` y `ΔL = 0.02 m`. La recta post-pico `λ(u) = (Fy + k_post (u − uy))/P_ref` y la esfera `u² + (psi P_ref λ)² = ΔL²` dan una raíz física `u = 0.019933604 m`, `λ = 0.325663958`, `F_int = 162.832 kN`. Struktal coincide con la fórmula cerrada y con OpenSees `ArcLength` (`alpha = psi ||f_ref|| = 0.005`, 23 valores, peor 1,7e-7 de la tolerancia).
- El predictor CALM y las correcciones de Newton usan LU para tangentes que pueden ser negativas o singulares; la adaptación de longitud y los reinicios siguen OOFEM `calmls.C`. En `tools/oracles/opensees_runner.py` las cargas se escalaron con una serie temporal lineal (`timeSeries Linear`) y `DisplacementControl` recibe `-initial` para la meseta perfectamente plástica.

## Ejemplo 3c — Pandeo lineal (implementado en Struktal; sin traducción fiel en los oráculos)

- **`V-BUCK-001`**: columna fija en la base y libre en punta (`L = 5 m`, `A = 0.01 m²`, `I33 = 1e-4 m⁴`, `I22 = 4e-4 m⁴`, `E = 200 GPa`, `P_ref = 1 MN`, 64 tramos). Factores críticos de Euler en los planos débil y fuerte: `1.9739208802` y `7.8956835209`; Struktal da errores relativos ~7,3e-10 y ~4,8e-10. Comprueba además la solución lineal de referencia (acortamiento, reacción y axil).
- **`V-BUCK-002`**: pórtico de dos columnas empotradas (`H = 4 m`) con viga (`B = 6 m`), carga vertical igual en ambos nudos superiores (`P_ref = 1 MN`) y grados fuera del plano restringidos. La referencia independiente es la primera pérdida de definición positiva del determinante continuo de viga-columna con funciones de estabilidad (`φ = L√(P/EI)`) en el plano X-Z, resuelto por bisección en `tools/gen_cases.py`: `λ = 8.247882873`; Struktal (64 tramos) da error relativo ~2,5e-9.
- `tools/oracles/opensees_runner.py`/`common.py` marcan `Buckling` como `n/a`: el script de OpenSees usado no traduce un problema de autovalores de pandeo (no hay una traducción directa y fiel con los elementos actuales). La validación es contra las referencias analíticas/continuas; `oracle_pending` frente a SAP2000.

## Ejemplo 4 — Grandes desplazamientos (solo OpenSees)

Voladizo horizontal de 5 m, `E = 200 GPa`, `I = 1e-4 m⁴`, `A = 0.01 m²`, carga vertical en punta `P = 600 kN`.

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
| Struktal | 0 (solo P-Delta, que no actúa sin axil; sin corotacional) | −1,2500 | −0,3750 |

Struktal no tiene transformación corotacional ni grandes desplazamientos (F12-004, fase 4).

## Ejemplo 5 — Historia temporal no lineal y enlaces no lineales (solo OpenSees)

```python
# SDOF no lineal: masa 1000 kg, zeroLength con Steel01 (k = 1e5 N/m, Fy = 1000 N, b = 0.02)
# carga escalón de 2000 N, Newmark 0.5/0.25, 500 pasos de 0.005 s
ops.uniaxialMaterial("Steel01", 1, 1000.0, 1.0e5, 0.02)
ops.element("zeroLength", 1, 1, 2, "-mat", 1, "-dir", 1)
ops.mass(2, 1000.0)
ops.integrator("Newmark", 0.5, 0.25); ops.analysis("Transient")
# desplazamiento máximo ≈ 1,02 m (elástico sería ≈ 0,04 m en la misma ventana)
```

- OpenSees: `zeroLength`/`twoNodeLink` con `ElasticPPGap`, `Hysteretic`, `ViscousDamper`, etc.; integración `Newmark`, `HHT`, `GeneralizedAlpha`.
- Struktal: `capabilities` declara `time_history` y `nonlinear_links` en `not_supported`; F11-001..004 y F04-007/F12-003 están `specified` (fases 5 y 3).
- Struktal ya cubre los materiales uniaxiales básicos con secciones de fibra (ejemplos 2 y 3) y las barras solo tracción/compresión portadas de PyNiteFEA (V-TC-001); los enlaces y la historia temporal siguen pendientes.

## Cómo reproducir la parte implementada

```bash
cargo build --release
./target/release/struktal verify --backend faer verification/cases/*/case.json
./target/release/struktal verify --backend skyline verification/cases/*/case.json
python3 tools/compare_engines.py --struktal target/release/struktal --engine opensees=/ruta/al/python/con/openseespy V-PD-001 V-PD-002 V-NL-001 V-NL-002 V-CTRL-001 V-CTRL-002 V-BUCK-001 V-BUCK-002
```

Salida esperada de `compare_engines.py`: `V-PD-001 LIN` `match`, `V-PD-001 PD` `FORM-DIFF`, `V-PD-002 LIN` `match`, `V-PD-002 PD` `ONLY-ST` (Struktal `physical_limit`, OpenSees devuelve números), `V-NL-001` y `V-NL-002` (lineal y no lineal) `match`, `V-CTRL-001` y `V-CTRL-002` `match`, y `V-BUCK-001`/`V-BUCK-002` `n/a` (pandeo lineal no traducido).
